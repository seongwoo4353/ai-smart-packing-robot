"""포장 세션: 관측 → 물성 → 상자 · 배치 시도 → 확정 → (놓기 → 확인)×N → 최종 확인.

LLM tool 과 기본 정책(baseline)이 같은 메서드를 쓴다. 메서드는 모두 JSON 으로 바꿀 수 있는 dict 를 돌려준다.
안전 장치(하네스)는 LLM 이 아니라 여기서 강제한다:
  - 확정(commit) 전에 더 작은 상자를 모두 시도했는지
  - 다음 물건을 놓기 전에 직전 단계를 확인(verify)했는지
  - 다시 놓기 횟수 제한
"""
from __future__ import annotations

import itertools
import json
import time
from dataclasses import replace
from pathlib import Path

from core.bin_packing import Placement

from .data_store import DataStore
from .motion_cost import MotionModel
from .packing_engine import PackingEngine, make_items, placement_dict
from .perception import Camera, Detector, save_frame
from .robot_sim import SimObserver, SimRobot


class PackingSession:
    def __init__(self, cfg: dict, store: DataStore, detector: Detector, robot: SimRobot,
                 observer: SimObserver, run_dir: Path, use_cameras: bool = False):
        self.cfg = cfg
        self.store = store
        self.engine = PackingEngine(store, cfg)
        self.detector = detector
        self.robot = robot
        self.observer = observer
        self.run_dir = run_dir
        cams = cfg.get("cameras", {})
        self.cams = {k: Camera(k, cams.get(k) if use_cameras else {"kind": "none"}) for k in ("wrist", "fixed")}
        cl = cfg.get("closed_loop", {})
        self.pos_tol = float(cl.get("pos_tol_mm", 10.0))
        self.max_retry = int(cl.get("max_retry", 2))

        self.items = []
        self.picks: dict[str, dict] = {}
        self.motion: dict | None = None            # 확정 계획의 움직임 비용
        self.plans: dict[str, tuple[str, object, dict]] = {}
        self.tried: dict[str, dict] = {}           # box_id → 가장 좋았던 시도 요약
        self.box_id: str | None = None
        self.steps: list[Placement] = []           # 확정된 목표 자리 (재계획 시 남은 부분 교체)
        self.cur = 0                               # 다음에 놓을 단계 index
        self.state: list[str] = []                 # 단계별: planned / placed / verified / accepted
        self.actual: dict[int, Placement | None] = {}
        self.retries: dict[int, int] = {}
        self.events: list[dict] = []
        self.finished = False                      # 모든 물건을 다 넣음 (여러 상자면 마지막 상자까지)
        self._pid = itertools.count(1)
        self.route_done = False                    # 마지막 단계: 가장 빠른 이동 경로(놓는 순서) 계산 여부
        self.route: dict | None = None
        self.left: list = []                       # 이번 상자에 못 넣고 남길 물건 (최대한 넣기 계획일 때)
        self.round_ok = False                      # 이번 상자 final_check 통과
        self.rounds: list[dict] = []               # 끝난 상자들의 결과 (여러 상자일 때)

    # ------------------------------------------------------------------ 공통
    def _log(self, kind: str, **kw):
        ev = {"t": round(time.time(), 2), "kind": kind, **kw}
        self.events.append(ev)
        return ev

    def _snap(self, tag: str) -> dict:
        paths = {}
        for name, cam in self.cams.items():
            if cam.kind == "none":
                continue
            p = save_frame(cam.capture(), self.run_dir / "images", f"{tag}_{name}")
            paths[name] = p or "캡처 실패"
        return paths

    # ------------------------------------------------------------------ 1. 관측 · 데이터
    def observe_table(self) -> dict:
        img = self.cams["fixed"].capture() if self.cams["fixed"].kind != "none" else None
        dets = self.detector.detect(img, "fixed")
        unknown = [d["class"] for d in dets if d["product_id"] not in self.store.ontology]
        known = [d for d in dets if d["product_id"] in self.store.ontology]
        self.items = make_items(known, self.store, self.engine.allow_tipping)
        # 집을 자리 (선반 좌표 mm). 인지가 위치를 안 주면 None → 움직임 비용에서 홈 위치로 가정
        self.picks = {it.instance_id: {"xy": d.get("table_xy_mm") or self.motion_home_xy(),
                                       "yaw_deg": float(d.get("table_yaw_deg", 0.0)), "height_mm": it.dims_mm[2],
                                       "known_xy": bool(d.get("table_xy_mm"))}
                      for it, d in zip(self.items, known)}
        imgp = save_frame(img, self.run_dir / "images", "table_fixed") if img is not None else ""
        out = {"items": [{"instance_id": it.instance_id, "product_id": it.product_id,
                          "name": self.store.ontology[it.product_id].get("name", ""),
                          "dims_on_table_mm": list(it.dims_mm),
                          "table_xy_mm": self.picks[it.instance_id]["xy"]} for it in self.items],
               "unknown_classes": unknown, "image": imgp or "(카메라 없음 · mock 인식)"}
        self._log("observe_table", n=len(self.items), unknown=unknown)
        return out

    def get_properties(self, product_ids: list[str] | None = None) -> dict:
        return self.store.ontology_dict(product_ids)

    def list_boxes(self) -> dict:
        return {"boxes": [{"box_id": b.box_id, "name": b.name, "inner_mm": list(b.inner),
                           "volume_l": round(b.volume / 1e6, 2)} for b in self.store.boxes],
                "items_volume_l": round(sum(it.volume for it in self.items) / 1e6, 2),
                "note": "부피가 작은 상자부터 정렬됨"}

    # ------------------------------------------------------------------ 2. 계획
    def try_pack(self, box_id: str, order: list[str] | None = None, group_same_kind: bool = False,
                 allow_tipping: bool | None = None) -> dict:
        if not self.items:
            return {"ok": False, "error": "먼저 observe_table 로 물건을 확인하세요"}
        res, summary = self.engine.try_pack(self.items, box_id, order, group_same_kind, allow_tipping)
        if res is not None and summary.get("ok"):
            pid = f"P{next(self._pid)}"
            self.plans[pid] = (box_id, res, {"order": order, "group_same_kind": group_same_kind})
            summary = {"plan_id": pid, **summary}
        prev = self.tried.get(box_id)
        if prev is None or (summary.get("complete") and not prev.get("complete")):
            self.tried[box_id] = summary
        self._log("try_pack", box_id=box_id, complete=summary.get("complete"), order=order,
                  group=group_same_kind, plan_id=summary.get("plan_id"))
        return summary

    def motion_home_xy(self) -> list[float]:
        return list(self.cfg.get("workspace", {}).get("home_tcp_mm", [367.4, 3.1, 219.3])[:2])

    def _motion_model(self, box_id: str) -> MotionModel:
        return MotionModel(self.cfg, self.store.box(box_id).inner[2])

    def motion_of(self, box_id: str, placements, n_fixed: int = 0):
        return self._motion_model(box_id).cost(list(placements), self.picks, n_fixed)

    def optimize_motion(self, box_id: str, top_k: int = 3) -> dict:
        """상자 box_id 에 다 들어가는 계획 후보를 모두 만들어 로봇 움직임(예상 시간)이 가장 작은 순으로 돌려준다."""
        if not self.items:
            return {"ok": False, "error": "먼저 observe_table"}
        all_c = self.engine.enumerate_plans(self.items, box_id)
        cands = self.engine.enumerate_plans(self.items, box_id, rules_only=True)
        if not cands:
            return {"ok": False, "box_id": box_id, "physically_fit_plans": len(all_c),
                    "error": "이 상자에 다 들어가면서 포장 조건을 지키는 계획이 없습니다"}
        w_floor = float(self.engine.prefs.get("floor_fill_weight_s", 0.0))

        def score(mc, r):   # 움직임(초) + 선호 '아래 부분 꽉 참' 벌점(초)
            return mc.seconds + w_floor * (1.0 - self.engine.floor_fill(r.placements, box_id))
        scored = sorted(((self.motion_of(box_id, r.placements), r, tip) for r, tip in cands),
                        key=lambda x: (score(x[0], x[1]), x[0].path_mm))
        # 비교 기준: 기본 try_pack 계획 (정렬 9가지 중 최선 = 움직임은 안 봄)
        base_r, _ = self.engine.try_pack(self.items, box_id)
        base_ok = base_r is not None and base_r.complete and not self.engine.violations(base_r.placements)
        base = self.motion_of(box_id, base_r.placements) if base_ok else None
        base_score = score(base, base_r) if base_ok else None
        ranked = []
        for mc, r, tip in scored[:max(1, top_k)]:
            pid = f"P{next(self._pid)}"
            self.plans[pid] = (box_id, r, {"motion_optimized": True, "used_tipping": tip})
            ranked.append({"plan_id": pid, "score_s": round(score(mc, r), 1),
                           "floor_fill": round(self.engine.floor_fill(r.placements, box_id), 3), **mc.as_dict(),
                           "order": [p.item.instance_id for p in r.placements],
                           "tipped_items": [p.item.instance_id for p in r.placements if p.tipped],
                           "height_used_mm": round(r.height_used, 1)})
        self.tried.setdefault(box_id, {"complete": True})
        self.tried[box_id]["complete"] = True
        best = scored[0][0]
        out = {"ok": True, "box_id": box_id, "candidates": len(cands),
               "physically_fit_candidates": len(all_c), "ranked": ranked,
               "default_plan_est_seconds": round(base.seconds, 1) if base else None,
               "saving_seconds": round(base.seconds - best.seconds, 1) if base else None,
               "default_plan_score_s": round(base_score, 1) if base_score is not None else None,
               "default_plan_floor_fill": round(self.engine.floor_fill(base_r.placements, box_id), 3) if base_ok else None,
               "score_rule": f"점수 = 움직임 예상(초) + {w_floor:g} × (1 − 바닥 채움률)",
               "picks_known": all(p.get("known_xy") for p in self.picks.values()),
               "next": "ranked[0].plan_id 로 commit_plan"}
        self._log("optimize_motion", box_id=box_id, candidates=len(cands), best=round(best.seconds, 1),
                  default=out["default_plan_est_seconds"])
        return out

    def pack_most(self) -> dict:
        """가장 큰 상자에도 다 안 들어갈 때만: 가장 큰 상자에 조건을 지키며 최대한(부피 최대) 넣는 계획을 만든다."""
        if not self.items:
            return {"ok": False, "error": "먼저 observe_table"}
        untried = [b.box_id for b in self.store.boxes if b.box_id not in self.tried]
        fits = [b for b, v in self.tried.items() if v.get("complete")]
        if untried:
            return {"ok": False, "error": f"상자 {untried} 를 아직 시도하지 않았습니다. 모든 상자에서 다 안 들어갈 때만 씁니다"}
        if fits:
            return {"ok": False, "error": f"상자 {fits} 에 다 들어갑니다. 그 상자로 확정하세요"}
        big = self.store.boxes[-1]
        hit = self.engine.max_subset(self.items, big.box_id)
        if hit is None:
            self._log("pack_most", ok=False)
            return {"ok": False, "box_id": big.box_id, "error": "가장 큰 상자에 넣을 수 있는 물건 묶음이 없습니다", "options": ["abort"]}
        r, tip, left, checks = hit
        pid = f"P{next(self._pid)}"
        self.plans[pid] = (big.box_id, r, {"partial": True, "left": [it.instance_id for it in left], "used_tipping": tip})
        vol_in = sum(p.item.volume for p in r.placements)
        self._log("pack_most", ok=True, box_id=big.box_id, packed=len(r.placements), left=[it.instance_id for it in left])
        return {"ok": True, "plan_id": pid, "box_id": big.box_id, "partial": True,
                "packed": [p.item.instance_id for p in r.placements], "left_for_next_box": [it.instance_id for it in left],
                "packed_volume_l": round(vol_in / 1e6, 2), "utilization": round(r.utilization, 3),
                "checked_combinations": checks, "rule": "부피가 가장 큰 묶음 (같으면 개수가 많은 쪽)",
                "next": "commit_plan(plan_id) → optimize_route → 놓기 · 확인 → final_check → start_next_box"}

    def commit_plan(self, plan_id: str, reason: str = "") -> dict:
        if plan_id not in self.plans:
            return {"ok": False, "error": f"모르는 plan_id {plan_id}", "known": list(self.plans)}
        box_id, res, params = self.plans[plan_id]
        partial = bool(params.get("partial"))
        if not res.complete and not partial:
            return {"ok": False, "error": "물건을 다 넣지 못한 계획은 확정할 수 없습니다 (모든 상자에 다 안 들어가면 pack_most)"}
        viol = self.engine.violations(res.placements)
        if viol:
            return {"ok": False, "error": "포장 조건을 어긴 계획은 확정할 수 없습니다", "rule_violations": viol}
        chosen = self.store.box(box_id)
        smaller_untried = [b.box_id for b in self.store.boxes
                           if b.volume < chosen.volume and b.box_id not in self.tried]
        if smaller_untried:
            return {"ok": False, "error": f"더 작은 상자 {smaller_untried} 를 아직 시도하지 않았습니다. "
                                          "가장 작은 상자 규칙(결정사항) 확인을 위해 먼저 try_pack 하세요"}
        smaller_fit = [b.box_id for b in self.store.boxes
                       if b.volume < chosen.volume and self.tried.get(b.box_id, {}).get("complete")]
        if smaller_fit:
            return {"ok": False, "error": f"더 작은 상자 {smaller_fit} 에 다 들어가는 계획이 있습니다. 그 상자로 확정하세요"}
        self.box_id = box_id
        self.steps = list(res.placements)
        self.motion = {**self.motion_of(box_id, self.steps).as_dict(), "floor_fill": round(self.engine.floor_fill(self.steps, box_id), 3)}
        self.state = ["planned"] * len(self.steps)
        self.cur = 0
        self.route_done, self.route = False, None
        ids = {p.item.instance_id for p in self.steps}
        self.left = [it for it in self.items if it.instance_id not in ids] if partial else []
        self._log("commit", plan_id=plan_id, box_id=box_id, reason=reason, params=params)
        # UI 알림 (/alert box_selected 와 같은 모양, 시험 환경은 기록만)
        alert = {"kind": "box_selected", "text": f"{chosen.name} 상자를 작업 위치에 놓아 주세요.", "code": "BOX_SELECTED"}
        return {"ok": True, "box_id": box_id, "steps": len(self.steps), "alert": alert,
                "motion_optimized": bool(params.get("motion_optimized")),
                "hint": "" if params.get("motion_optimized") else "optimize_motion 을 안 거친 계획입니다 (움직임이 더 작은 계획이 있을 수 있음)",
                "est_seconds": self.motion["est_seconds"], "partial": partial,
                "left_for_next_box": [it.instance_id for it in self.left],
                "next": "optimize_route 로 가장 빠른 이동 경로(놓는 순서)를 계산한 뒤 execute_next_step"}

    # ------------------------------------------------------------------ 2-1. 마지막 계산: 가장 빠른 이동 경로
    def _route_remaining(self) -> dict:
        model = self._motion_model(self.box_id)
        before = model.cost(self.steps, self.picks, self.cur)
        done = self._done_actuals()
        start = model.home
        r = self.engine.route_order(self.steps[self.cur:], self.box_id, done,
                                    lambda p: model.segment(p, self.picks), start, model.home)
        if r is None:
            return {"ok": False, "error": "놓을 수 있는 순서를 찾지 못했습니다 (계획 순서 유지)", "before": before}
        new, _ = r
        self.steps = self.steps[:self.cur] + new
        after = model.cost(self.steps, self.picks, self.cur)
        self.motion = {**after.as_dict(), "floor_fill": round(self.engine.floor_fill(self.steps, self.box_id), 3),
                       "route_saving_s": round(before.seconds - after.seconds, 1)}
        return {"ok": True, "before": before, "after": after}

    def optimize_route(self) -> dict:
        """확정한 배치(자리)는 그대로 두고, 놓는 순서만 바꿔 로봇 이동이 가장 빠른 경로를 계산한다 (실행 전 마지막 계산)."""
        if (e := self._need_commit()):
            return e
        if self.cur > 0:
            return {"ok": False, "error": "이미 놓기를 시작했습니다 (재계획 때는 자동으로 다시 계산)"}
        old = [p.item.instance_id for p in self.steps]
        r = self._route_remaining()
        if not r["ok"]:
            return {"ok": False, "error": r["error"]}
        self.route_done = True
        b, a = r["before"], r["after"]
        self.route = {"before_s": round(b.seconds, 1), "after_s": round(a.seconds, 1),
                      "before_path_mm": round(b.path_mm), "after_path_mm": round(a.path_mm),
                      "old_order": old, "new_order": [p.item.instance_id for p in self.steps]}
        self._log("optimize_route", **{k: v for k, v in self.route.items() if not k.endswith("order")})
        return {"ok": True, **self.route, "saving_s": round(b.seconds - a.seconds, 1),
                "checked": "모든 놓는 순서 중 (그 순간 받침 · 손가락 공간 · 귀중품 마지막을 지키는 것만) 이동 거리 최소",
                "next": "execute_next_step"}

    # ------------------------------------------------------------------ 3. 실행 · 폐루프
    def _need_commit(self):
        if self.box_id is None:
            return {"ok": False, "error": "확정된 계획이 없습니다 (commit_plan 먼저)"}
        return None

    def execute_next_step(self) -> dict:
        if (e := self._need_commit()):
            return e
        if not self.route_done:
            return {"ok": False, "error": "실행 전에 optimize_route 로 가장 빠른 이동 경로를 계산하세요"}
        if self.cur > 0 and self.state[self.cur - 1] not in ("verified", "accepted"):
            return {"ok": False, "error": f"{self.cur}단계를 아직 확인(verify_step)하지 않았거나 문제가 남아 있습니다"}
        if self.cur >= len(self.steps):
            return {"ok": False, "error": "모든 단계를 놓았습니다. final_check 하세요"}
        i = self.cur
        tgt = self.steps[i]
        self.actual[i] = self.robot.place(i + 1, tgt)
        self.state[i] = "placed"
        self.cur += 1
        self._log("execute", step=i + 1, instance=tgt.item.instance_id, tipped=tgt.tipped)
        return {"ok": True, "step": i + 1, "of": len(self.steps), "target": placement_dict(i + 1, tgt),
                "note": "밀어서 세우기 · 눕히기 동작 포함" if tgt.tipped else "",
                "next": "verify_step 으로 놓인 자리를 확인하세요"}

    def _done_actuals(self, exclude: int | None = None) -> list[Placement]:
        return [self.actual[j] for j in range(len(self.steps))
                if j != exclude and self.state[j] in ("verified", "accepted") and self.actual.get(j) is not None]

    def verify_step(self) -> dict:
        if (e := self._need_commit()):
            return e
        i = self.cur - 1
        if i < 0 or self.state[i] != "placed":
            return {"ok": False, "error": "확인할 단계가 없습니다 (execute_next_step 먼저)"}
        tgt = self.steps[i]
        images = self._snap(f"step{i + 1}")
        obs = self.observer.observe(self.actual[i])
        out = {"ok": True, "step": i + 1, "instance_id": tgt.item.instance_id, "images": images or "(카메라 없음)"}
        if not obs["found"]:
            out.update(status="missing", detail="손목 카메라 확인 영역에 물건이 없음 (떨어뜨렸거나 놓기 실패)",
                       options=["retry_step", "abort"])
        else:
            tc = [tgt.pos_mm[0] + tgt.size_mm[0] / 2, tgt.pos_mm[1] + tgt.size_mm[1] / 2]
            dx, dy = obs["center_mm"][0] - tc[0], obs["center_mm"][1] - tc[1]
            err = (dx * dx + dy * dy) ** 0.5
            rotated = abs(obs["footprint_mm"][0] - tgt.size_mm[0]) > 5
            act = self.actual[i]
            # 관측값으로 실제 자리 갱신 (다음 검사 · 재계획은 관측 자리를 기준으로)
            act = replace(act, pos_mm=(obs["center_mm"][0] - act.size_mm[0] / 2,
                                       obs["center_mm"][1] - act.size_mm[1] / 2, act.pos_mm[2]))
            self.actual[i] = act
            physical = self.engine.check_actual(act, self.box_id, self._done_actuals(exclude=i))
            out.update(offset_mm=[round(dx, 1), round(dy, 1)], error_mm=round(err, 1), rotated_90=rotated,
                       tol_mm=self.pos_tol)
            rule_viol = self.engine.violations(self._done_actuals(exclude=i) + [act])
            out["rule_violations"] = rule_viol
            if not rotated and err <= self.pos_tol and not physical and not rule_viol:
                self.state[i] = "verified"
                out.update(status="ok")
            else:
                blocking = self._blocks_remaining(i, act)
                out.update(status="collision" if physical else ("rotated" if rotated else
                                                                ("offset" if err > self.pos_tol else "rule_violation")),
                           physical_problem=physical or "없음",
                           remaining_steps_blocked=blocking,
                           cause_hint=("앞 단계 물건의 실제 자리 때문에 이 목표 자리가 안 맞을 수 있음 → 같은 자리 다시 놓기보다 "
                                       "replan_remaining 검토" if physical and self._done_actuals(exclude=i) else ""),
                           options=(["retry_step", "abort"] if physical else
                                    ["retry_step", "accept_step (그 자리 인정 → 막힌 단계 있으면 replan_remaining)"]))
        out["retries_left"] = self.max_retry - self.retries.get(i, 0)
        self._log("verify", step=i + 1, status=out.get("status"), error_mm=out.get("error_mm"))
        return out

    def _blocks_remaining(self, i: int, act: Placement) -> list[int]:
        """단계 i 가 실제 자리 act 에 있을 때, 남은 목표 자리 중 못 쓰게 된 단계 번호.
        남은 단계는 앞 단계가 계획대로 놓인다고 보고 차례로 검사한다 (상자 안 · 겹침 · 지지율은 계획 기준 70%)."""
        others = self._done_actuals(exclude=i) + [act]
        blocked = []
        for j in range(i + 1, len(self.steps)):
            if self.engine.check_actual(self.steps[j], self.box_id, others,
                                        min_support=self.engine.pcfg.min_support_ratio):
                blocked.append(j + 1)
            else:
                others.append(self.steps[j])
        return blocked

    def retry_step(self) -> dict:
        if (e := self._need_commit()):
            return e
        i = self.cur - 1
        if i < 0 or self.state[i] != "placed":
            return {"ok": False, "error": "다시 놓을 단계가 없습니다"}
        n = self.retries.get(i, 0)
        if n >= self.max_retry:
            return {"ok": False, "error": f"{i + 1}단계 다시 놓기 {self.max_retry}회를 넘었습니다. accept_step · abort 중 고르세요"}
        self.retries[i] = n + 1
        self.actual[i] = self.robot.place(i + 1, self.steps[i])
        self._log("retry", step=i + 1, n=n + 1)
        return {"ok": True, "step": i + 1, "retry": n + 1, "next": "verify_step 으로 다시 확인하세요"}

    def accept_step(self, reason: str = "") -> dict:
        i = self.cur - 1
        if i < 0 or self.state[i] != "placed" or self.actual.get(i) is None:
            return {"ok": False, "error": "인정할 수 있는 단계가 없습니다 (놓였고 물건이 보이는 단계만)"}
        if (p := self.engine.check_actual(self.actual[i], self.box_id, self._done_actuals(exclude=i))):
            return {"ok": False, "error": f"물리 문제가 있어 인정할 수 없습니다: {p}"}
        self.state[i] = "accepted"
        blocked = self._blocks_remaining(i, self.actual[i])
        self._log("accept", step=i + 1, reason=reason, blocked=blocked)
        return {"ok": True, "step": i + 1, "remaining_steps_blocked": blocked,
                "next": "replan_remaining 필요" if blocked else "execute_next_step 계속"}

    def replan_remaining(self) -> dict:
        if (e := self._need_commit()):
            return e
        done = self._done_actuals()
        remaining = [self.steps[j].item for j in range(self.cur, len(self.steps))]
        if not remaining:
            return {"ok": True, "note": "남은 물건 없음"}
        res, summary = self.engine.try_pack(remaining, self.box_id, fixed=tuple(done))
        if res is not None and res.complete and self.engine.violations(res.placements):
            ok = self.engine.enumerate_plans(remaining, self.box_id, fixed=tuple(done), rules_only=True)
            res = min(ok, key=lambda x: x[0].height_used)[0] if ok else None
        if res is None or not res.complete:
            self._log("replan", ok=False)
            return {"ok": False, "box_id": self.box_id, "unplaced": summary.get("unplaced"),
                    "detail": "놓인 물건을 그대로 두고는 남은 물건이 다 안 들어갑니다", "options": ["abort"]}
        new = list(res.placements[len(done):])
        self.steps = self.steps[:self.cur] + new
        self.state = self.state[:self.cur] + ["planned"] * len(new)
        self.motion = {**self.motion_of(self.box_id, self.steps).as_dict(), "floor_fill": round(self.engine.floor_fill(self.steps, self.box_id), 3)}
        self._route_remaining()                     # 남은 물건도 가장 빠른 경로로
        new = self.steps[self.cur:]
        self._log("replan", ok=True, n=len(new))
        return {"ok": True, "new_remaining": [placement_dict(self.cur + k + 1, p) for k, p in enumerate(new)]}

    def final_check(self) -> dict:
        if (e := self._need_commit()):
            return e
        pending = [j + 1 for j, s in enumerate(self.state) if s not in ("verified", "accepted")]
        images = self._snap("final")
        rule_viol = self.engine.violations(self._done_actuals())
        all_in = not pending and self.cur == len(self.steps) and not rule_viol
        self.round_ok = all_in
        self.finished = all_in and not self.left
        self._log("final_check", ok=all_in, pending=pending, left=len(self.left))
        out = {"ok": all_in, "box_id": self.box_id, "placed": sum(s in ("verified", "accepted") for s in self.state),
               "total": len(self.steps), "pending_steps": pending, "rule_violations": rule_viol, "images": images or "(카메라 없음)"}
        if all_in and self.left:
            out.update(all_items_packed=False, left_on_table=[it.instance_id for it in self.left],
                       next="이 상자를 닫고 start_next_box 로 남은 물건 상태를 새로 정의한 뒤, 작은 상자부터 다시 판단")
        else:
            out["all_items_packed"] = self.finished
        return out

    def start_next_box(self) -> dict:
        """지금 상자를 마치고(닫음), 작업대에 남은 물건으로 상태를 새로 정의한다. 이후 상자 고르기부터 다시 판단."""
        if not (self.round_ok and self.left):
            return {"ok": False, "error": "지금 상자를 final_check 로 마쳤고 남은 물건이 있을 때만 씁니다"}
        self.rounds.append(self._round_report())
        img = self._snap(f"table_after_box{len(self.rounds)}")     # 고정 카메라로 작업대 다시 확인 (시험: mock)
        self.items = list(self.left)                                # 새 상태 = 작업대에 남은 물건 (집을 자리는 그대로)
        self.left, self.round_ok = [], False
        self.plans, self.tried = {}, {}
        self.box_id, self.steps, self.state, self.cur = None, [], [], 0
        self.actual, self.retries = {}, {}
        self.motion, self.route, self.route_done = None, None, False
        self._log("start_next_box", n=len(self.items), boxes_done=[r["box_id"] for r in self.rounds])
        return {"ok": True, "boxes_done": [r["box_id"] for r in self.rounds],
                "new_state": {"items": [{"instance_id": it.instance_id, "dims_on_table_mm": list(it.dims_mm)} for it in self.items],
                              "items_volume_l": round(sum(it.volume for it in self.items) / 1e6, 2)},
                "images": img or "(카메라 없음)",
                "alert": {"kind": "box_done", "text": f"{len(self.rounds)}번째 상자를 닫고 빈 상자를 준비해 주세요.", "code": "NEXT_BOX"},
                "next": "남은 물건만으로 다시: list_boxes → 작은 상자부터 try_pack → optimize_motion → commit_plan → optimize_route …"}

    def abort(self, reason: str) -> dict:
        self._log("abort", reason=reason)
        return {"ok": True, "aborted": True, "alert": {"kind": "plan_failed", "text": reason, "code": "ABORTED"}}

    # ------------------------------------------------------------------ 결과
    def report(self) -> dict:
        cur = self._round_report()
        out = {**cur, "finished": self.finished}
        if self.rounds:
            out["rounds"] = self.rounds + [cur]
            out["boxes"] = [r["box_id"] for r in out["rounds"]]
        return out

    def _round_report(self) -> dict:
        from .packing_engine import core_box
        box = self.store.box(self.box_id) if self.box_id else None
        steps = []
        for j, p in enumerate(self.steps):
            a = self.actual.get(j)
            steps.append({**placement_dict(j + 1, p), "state": self.state[j],
                          "actual_pos_mm": [round(v, 1) for v in a.pos_mm] if a else None,
                          "actual_size_mm": [round(v, 1) for v in a.size_mm] if a else None})
        ws = self.cfg.get("workspace", {})
        mc = self.motion_of(self.box_id, self.steps) if box and self.steps else None
        workspace = {"home_mm": ws.get("home_tcp_mm"), "box_origin_mm": ws.get("box_origin_mm"),
                     "box_yaw_deg": ws.get("box_yaw_deg", 0.0), "stopper_mm": ws.get("stopper_mm"),
                     "picks": [{"instance_id": it.instance_id, "product_id": it.product_id,
                                "xy": self.picks[it.instance_id]["xy"], "yaw_deg": self.picks[it.instance_id]["yaw_deg"],
                                "dims_mm": list(it.dims_mm)} for it in self.items if it.instance_id in self.picks],
                     "waypoints": mc.waypoints if mc else []}
        return {"box_id": self.box_id, "finished": self.round_ok or self.finished,     # 이 상자 기준 (전체 완료는 report()["finished"])
                "round": len(self.rounds) + 1, "left_on_table": [it.instance_id for it in self.left],
                "route": self.route,
                "motion": self.motion, "workspace": workspace,
                "rules": [k for k, v in self.engine.rules.items() if v is True],
                "rule_violations_actual": self.engine.violations(self._done_actuals()),
                "items_info": {it.instance_id: {"temperature": it.temperature, "weight_g": it.weight_g,
                                                "valuable": it.is_valuable, "shape": it.shape,
                                                "grip_width_mm": it.grip_width_mm} for it in self.items},
                "box_name": box.name if box else None,
                "box_inner_mm": list(core_box(box).inner_mm) if box else None,   # 계산 좌표계: x=긴 변, y=짧은 변
                "steps": steps,
                "tried": {k: v.get("complete") for k, v in self.tried.items()},
                "events": self.events}

    def dump(self, extra: dict | None = None) -> Path:
        self.run_dir.mkdir(parents=True, exist_ok=True)
        p = self.run_dir / "report.json"
        p.write_text(json.dumps({**self.report(), **(extra or {})}, ensure_ascii=False, indent=1), encoding="utf-8")
        return p
