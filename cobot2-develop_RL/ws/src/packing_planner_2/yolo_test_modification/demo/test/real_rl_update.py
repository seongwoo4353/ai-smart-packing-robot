#!/usr/bin/env python3
"""실제 로봇 강화학습: 에포크 결과를 점수로 기록하고(record), 모아서 한 번에 PPO 를 갱신한다(update). (2026-12-01)

점수 규칙은 packing_planner/phase2_reward.py (가상 학습과 같음): 실패한 물건 <= -5 < 0 <= 성공한 물건.
  record --episode ep.pt --result result.json      결과를 ep.json 으로 남김 (아직 배우지 않음)
  update --checkpoint ppo_5mm.pt ep1.pt ep2.pt ...  모은 에포크의 평균을 빼고 한 번 갱신. 실패한 선택은 항상 내려간다
"""
import argparse
import functools
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ws/src/packing_planner"))

import torch                                                  # noqa: E402

from packing_planner import phase2_reward as points           # noqa: E402
from packing_planner.phase2_cli import step_stats             # noqa: E402
from packing_planner.phase2_ppo import (CRITIC_SCALE, INPUTS, TwoPolicy, episode_returns, load_state, lower_failed,  # noqa: E402
                                        policy_parameters, reset_critic, update, value_parameters)

MIN_STD = 0.5        # 10번이 다 비슷하면 작은 차이를 부풀리지 않게
# 숨은 실패 규칙으로 비교해 정함 (2026-12-01, 시드 4개): 3e-4 · 4번은 10배치 뒤에도 안 배움(실패율 0.475 → 0.469),
# 1e-3 · 12번 + 지난 기록(가치망 · 실패 기억)은 0.377 (20배치 0.342). 지난 선택을 정책에 다시 쓰면 도움이 안 돼 쓰지 않음
# 196 에포크 시뮬(2026-12-02): 1e-3 · 12 · 0.1 은 갱신마다 엔트로피가 오르내리기만 함 → 한 번에 덜 움직이게
# 2차 학습(12-02): 엔트로피 1.7 ~ 2.2 정체, 갱신마다 확률 변화 2 ~ 10% → 한 번에 조금 더 움직이게 (갱신 간격 10 이라 중간값)
POLICY_LR = 7.5e-4
# 2026-12-03 (v6 갱신 강화): 갱신이 빠르고 많이 되도록 반복 6 → 10, 최대 폭 0.05 → 0.08 고정 (환경변수로 되돌릴 수 있음)
EPOCHS = int(os.environ.get("PPO_EPOCHS", "10"))
TARGET_KL = float(os.environ.get("TARGET_KL", "0.08"))
ORDER_LR_MULT = float(os.environ.get("ORDER_LR_MULT", "2.0"))   # 2026-12-02: 순서 정책(actor_a) 머리만 학습률 × 이 값 (자리 정책 · 인코더는 그대로)
TARGET_KL_EARLY, KL_EARLY_UPDATES = 0.08, 5                     # 2026-12-02: 가치망 먼저 뒤 처음 5번 정책 갱신은 한 번에 더 크게 (그 뒤 TARGET_KL)
# 가치망 오차가 손실 대부분 → 갱신 전 가치망 맞추기 10 → 30 번 (계산만 늘고 시뮬은 그대로)
FIT_CRITIC, KEEP_FAILED = 30, 60          # KEEP_FAILED: 지난 실패(최근 40 에포크, rl_db.PAST)를 내리는 계산의 최대 반복 수
# 엔트로피 가중치 (2026-12-02): 조합이 146 가지로 늘어 처음엔 더 고르게 탐색하고, 갱신이 쌓이면 줄인다
ENTROPY_START, ENTROPY_END, ENTROPY_HOLD, ENTROPY_UNTIL = 0.02, 0.005, 10, 30


def entropy_weight(updates):
    """지금까지 갱신 횟수 → 엔트로피 가중치. 처음 HOLD 번은 START, UNTIL 번까지 곧게 줄여 END."""
    if updates <= ENTROPY_HOLD:
        return ENTROPY_START
    k = min(1.0, (updates - ENTROPY_HOLD) / (ENTROPY_UNTIL - ENTROPY_HOLD))
    return round(ENTROPY_START + (ENTROPY_END - ENTROPY_START) * k, 5)


def metrics(paths):
    """갱신마다 볼 지표: 물건당 정책 탓 · 외부 원인 실패율, 성공한 물건의 놓기 점수(바닥 - J4) 평균."""
    parts = [p for x in paths for p in json.loads(x.with_suffix(".json").read_text()).get("parts", [])]
    ok = [p for p in parts if p.get("cause") is None and p["points"] >= 0]
    n = max(1, len(parts))
    return {"items": len(parts), "policy_fail_rate": round(sum(p.get("cause") == "policy" for p in parts) / n, 3),
            "external_fail_rate": round(sum(p.get("cause") == "external" for p in parts) / n, 3),
            "place_points": round(sum(p["place"] for p in ok) / max(1, len(ok)), 3)}   # 바닥 - J4 (목적함수)


def save(obj, path):
    tmp = path.with_name(path.name + ".tmp")
    torch.save(obj, tmp)
    os.replace(tmp, path)                                     # 계획 노드가 읽는 중에 깨지지 않게


def save_json(obj, path):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False))
    os.replace(tmp, path)


def by_product(ep, outcomes, cv):
    """물건별 결과를 첫 계획(에피소드)의 선택 순서로 다시 줄 세운다 (2026-12-02). 다시 집기 · 재계획으로 결과 순서가 바뀌어도
    상품 ID 로 맞춘다. 상품 ID 가 없거나 에피소드에 상품 목록이 없으면 그대로. 결과가 없는 물건부터 뒤는 배우지 않는다."""
    pids = list(ep.get("items") or [])
    if not pids or not outcomes or not all(o.get("product_id") for o in outcomes):
        return outcomes, cv
    pool = {}
    for k, o in enumerate(outcomes):
        pool.setdefault(o["product_id"], []).append(k)
    order = []
    for pid in pids[:len(ep["trace"])]:
        if not pool.get(pid):
            break
        order.append(pool[pid].pop(0))
    if order == list(range(len(outcomes))):
        return outcomes, cv
    cv = dict(cv)
    for key in ("floor_cells", "floor_gain", "spot"):
        if isinstance(cv.get(key), list) and len(cv[key]) == len(outcomes):
            cv[key] = [cv[key][k] for k in order]
    return [outcomes[k] for k in order], cv


def score(ep, result):
    """시도한 물건마다 점수(raw) · 실패 여부 · 내역. result: {"outcomes": [...], "cv": {...}, "cv_apply": bool}."""
    outcomes, cv, use_cv = result["outcomes"], result.get("cv") or {}, bool(result.get("cv_apply"))
    outcomes, cv = by_product(ep, outcomes, cv)
    rows = ep["trace"][:len(outcomes)]
    vols = [float(s[0]) * float(s[1]) * float(s[2]) for s in (ep.get("sizes") or [])][:len(rows)]
    order = points.loaded_order(vols, [not points.failed(o) for o in outcomes]) if len(vols) == len(rows) else [r["order"] for r in rows]
    every = len(outcomes) == len(ep["trace"]) and not any(points.failed(o) for o in outcomes) and not ep.get("left")
    out, flags, parts = [], [], []
    # 완료 점수: 다 담았을 때 주문 전체 몫을 담은 물건 모두에 나눔 (v3). 개선은 마지막 물건의 기록에 있다
    total = points.final_points(rows[-1]["improvement"], cv.get("iou"), use_cv) if every and rows else 0.0
    for k, (row, o) in enumerate(zip(rows, outcomes)):
        bad = points.failed(o)
        floor = row.get("floor_cells", 0)
        foot = 0.0
        if use_cv and cv.get("floor_cells") and k < len(cv["floor_cells"]) and cv["floor_cells"][k] is not None:
            floor = cv["floor_cells"][k]                      # J5: 계획이 아니라 카메라로 본 바닥 칸 증가
            foot = points.foot_penalty(floor, row.get("floor_cells"))   # 계획과 바닥 면적 차이 (넘어뜨림 · 밀기 결과 확인)
        spot = (cv.get("spot") or [None] * len(rows))[k] if use_cv and k < len(cv.get("spot") or []) else None
        h = (ep.get("sizes") or [[0, 0, None]] * len(rows))[k][2] if k < len(ep.get("sizes") or []) else None
        moved = 0.0 if bad else points.moved_penalty(spot, bool(row.get("roll")), h)
        place = points.placement_points(floor, row["j4"]) - foot - moved
        final = total / len(rows) if every else 0.0
        p = points.item_points(order[k], place, final, o, stack=row.get("stack", 0))
        out.append(round(p, 3))
        flags.append(bad)
        parts.append({"id": row["id"], "order": order[k], "stack": row.get("stack", 0), "retries": int(o.get("retries") or 0),
                      "product_id": o.get("product_id"), "spot": spot, "moved": round(moved, 3),
                      "place": 0.0 if bad else round(place, 3),
                      "final": 0.0 if bad else round(final, 3), "flat": o.get("flat"), "grasp": o.get("grasp"),
                      "stuck_s": o.get("stuck_s"), "cause": points.cause(o), "foot_diff": round(foot, 3), "points": round(p, 3)})
    return out, flags, parts, every


def steps_of(path):
    """시도한 선택만 (그 뒤 물건은 결과가 없어 배우지 않음). → (steps, 정책 탓 실패 여부, 마지막 선택의 학습 가중치)
    외부 원인 실패(집기 · 멈춤 · 주입 고장)는 확률을 강제로 내리는 대상에서 빼고, 가중치 w 만큼만 배운다
    (phase2_reward.EXTERNAL_WEIGHT, phase2_ppo.update weight)."""
    ep, result = torch.load(path, map_location="cpu", weights_only=True), json.loads(path.with_suffix(".json").read_text())
    steps = [[s["rows"], torch.tensor(s["i"]), torch.tensor(s["j"]), s["logp"], s["value"], p / points.SCALE]
             for s, p in zip(ep["steps"], result["points"])]
    if steps and result.get("left"):                          # 못 담은 물건 벌점은 마지막 선택에 (할인율로 앞 선택까지 전해짐)
        steps[-1][-1] -= points.LEFT * result["left"] / points.SCALE
    if any(r.shape[1] != INPUTS for s in steps for r in s[0]):
        sys.exit(f"{path.name}: 입력 {INPUTS}개로 바뀌기 전 기록이라 배우지 않음")
    causes = [p.get("cause") for p in result.get("parts", [])] or [None] * len(steps)
    causes = [c or ("policy" if f else None) for c, f in zip(causes, result["failed"])]
    policy_failed = [c == "policy" for c in causes]
    outcomes = (result.get("result") or {}).get("outcomes") or []
    def before_box(o):
        # 상자에 가기 전에 실패(못 잡음 · 놓침 · 넘어뜨림 · 멈춤): 자리 선택은 실행 안 됨 → 그 선택은 순서만 배움 (2026-12-02)
        return not o.get("at_place") and (o.get("grasp") in ("missed", "dropped") or bool(o.get("stopped"))
                                          or bool(set(o.get("faults") or []) & {"abort", "ik", "slip", "tipped", "skipped"}))
    weights, only = [], []                                     # 선택마다 (건너뛰기로 중간에 실패가 있을 수 있음)
    for k, c in enumerate(causes):
        o = outcomes[k] if k < len(outcomes) else {}
        ext = c == "external"
        weights.append(points.learn_weight({**o, "cause": "external"}) if ext else 1.0)
        only.append(bool(ext and before_box(o)))
    olds = [t.get("logp_a") for t in ep["trace"][:len(steps)]]
    w = weights[-1] if weights else 1.0
    return steps, policy_failed, w, {"order_only": only[-1] if only else False, "order_only_steps": only, "weights": weights,
                                     "logp_a": olds if all(v is not None for v in olds) else None}


def record(args):
    ep = torch.load(args.episode, map_location="cpu", weights_only=True)
    result = json.loads(args.result.read_text())
    pts, flags, parts, every = score(ep, result)
    if not pts:
        sys.exit("시도한 물건이 없음")
    left = len(ep.get("left") or [])                          # 상자에 안 들어가 계획하지 못한 물건
    out = {"reward": round(points.epoch_points(pts) - points.LEFT * left, 3), "points": pts, "failed": flags, "parts": parts,
           "all_loaded": every, "left": left,
           "box": ep["box"], "positions": ep["positions"], "model": ep["model"], "objective": ep["objective"],
           "greedy": ep["greedy"], "score_version": points.VERSION}
    save_json({**out, "result": result, "used": False}, args.episode.with_suffix(".json"))
    print(json.dumps(out, ensure_ascii=False))


def best_positions(policy, steps):
    """선택마다 지금 정책이 가장 좋다고 보는 자리 (상자 안 최소 모서리, mm)."""
    out = []
    with torch.no_grad():
        for s in steps:
            a, _, _, _ = policy.distributions(s[0], selected=s[1])
            i = int(a.logits.argmax())
            _, b, _, _ = policy.distributions(s[0], selected=torch.tensor(i))
            r = s[0][i][int(b.logits.argmax())]
            out.append([round(float((r[3 + k] - r[k] / 2) * r[6 + k] * 400), 1) for k in range(3)])
    return out


# 2026-12-03 (v5): 로컬 기록을 학습에 씀 (RLDB=off 면 지난 기록이 0 이었음)
#   ① 가치망 · 실패 기억: 최근 PAST_LOCAL 개 (이어서 쓰는 점수 규칙 LINKED 만, 이 컴퓨터의 YOLO 기록)
#   ② 정책 갱신: 최근 REPLAY 개 중 지금 정책과 확률 차이가 작은 기록만 같이 (PPO 비율 자르기). 0 이면 끔
#   A  조합 기준: 같은 조합의 지난 평균 점수를 이득 계산 기준에 섞음 (조합 난이도 차이를 빼고 정책 선택 차이를 봄)
PAST_LOCAL = int(os.environ.get("PAST_LOCAL", "60"))
REPLAY = int(os.environ.get("REPLAY", "50"))                    # 다시 쓸 후보: 최근 이만큼 (0 이면 ② 끔)
REPLAY_MAX_DRIFT = float(os.environ.get("REPLAY_MAX_DRIFT", "0.3"))    # 선택당 |지금 로그 확률 − 기록된 로그 확률| 평균 한도 (넘으면 비율 자르기가 거의 다 막음)
REPLAY_MAX_USES = int(os.environ.get("REPLAY_MAX_USES", "2"))   # 기록 하나를 다시 쓰는 최대 횟수 (같은 우연한 결과를 여러 번 배우지 않게)
REPLAY_WEIGHT = float(os.environ.get("REPLAY_WEIGHT", "0.5"))   # 다시 쓰는 기록의 이득 배율 (새 기록이 주도)
COMBO_BASELINE = os.environ.get("COMBO_BASELINE", "on") == "on"
# ② 자동 조절 (2026-12-03): 같은 설정으로 AUTO_WINDOW 번 갱신하면 정책 갱신이 잘 되는지 보고, 문제가 보이면 지난 기록 몫을
#   AUTO_STEPS 순서로 한 단계씩 줄임 (0.5 → 0.3 → 끔). REPLAY · REPLAY_WEIGHT 를 직접 주거나 REPLAY_AUTO=off 면 자동 안 함
REPLAY_AUTO = os.environ.get("REPLAY_AUTO", "on") == "on" and "REPLAY" not in os.environ and "REPLAY_WEIGHT" not in os.environ
AUTO_WINDOW, AUTO_STEPS = 5, (0.5, 0.3, 0.0)
AUTO_FLIPS, AUTO_DROP, AUTO_VALUE_UP = 3, 0.6, 1.5      # 오르내림 횟수 · 한 번에 이 비율 아래로 떨어지면 너무 큼 · 가치망 오차 배율


def auto_state(path):
    try:
        d = json.loads(Path(path).read_text())
        if isinstance(d.get("hist"), list) and d.get("weight") in AUTO_STEPS:
            return d
    except (OSError, json.JSONDecodeError):
        pass
    return {"weight": AUTO_STEPS[0], "hist": [], "since": 0, "log": []}


def replay_problem(hist, since):
    """같은 설정 구간(since 부터)의 최근 AUTO_WINDOW 번 갱신으로 판단. 문제 이유 문자열 또는 None (괜찮음 · 아직 모자람)."""
    cur = hist[since:]
    if len(cur) < AUTO_WINDOW:
        return None
    w = cur[-AUTO_WINDOW:]
    e = [h["e0"] for h in w]
    for h in w:
        if h["e1"] < h["e0"] * AUTO_DROP:
            return f"한 번에 엔트로피가 {h['e0']:.2f} → {h['e1']:.2f} 로 크게 떨어짐 (너무 크게 움직임)"
    d = [b - a for a, b in zip(e, e[1:])]
    flips = sum(1 for a, b in zip(d, d[1:]) if a * b < 0)
    if e[-1] >= e[0] and flips >= AUTO_FLIPS:
        return f"엔트로피가 안 내려가고 오르내림 ({e[0]:.2f} → {e[-1]:.2f}, 방향 바뀜 {flips}번)"
    before = hist[max(0, len(hist) - 2 * AUTO_WINDOW):len(hist) - AUTO_WINDOW]
    if len(before) == AUTO_WINDOW:
        v0, v1 = sum(h["vl"] for h in before) / AUTO_WINDOW, sum(h["vl"] for h in w) / AUTO_WINDOW
        if v1 > AUTO_VALUE_UP * v0 and v1 > 3.0:
            return f"가치망 오차가 커짐 ({v0:.1f} → {v1:.1f})"
    return None
COMBO_MIN = 2                                                   # 같은 조합 지난 기록이 이만큼 있어야 기준으로 씀
# ① · ② · A 가 쓰는 지난 기록의 고장 주입 설정 (2026-12-03): 지금 학습과 같은 조건(off)만. all 이면 거르지 않음
PAST_FAULTS = os.environ.get("PAST_FAULTS", "off")


def faults_by_episode(folder):
    """loop_log.jsonl 에서 에피소드 파일 이름 → 고장 주입 설정 (off / real / hard)."""
    out = {}
    log = Path(folder).parent / "loop_log.jsonl"
    try:
        for line in log.read_text(encoding="utf-8").splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            ep, st = r.get("episode"), r.get("settings")
            if isinstance(st, str):
                try:
                    st = json.loads(st)
                except json.JSONDecodeError:
                    st = {}
            if ep and isinstance(st, dict) and st.get("faults"):
                out[Path(ep).name] = st["faults"]
    except OSError:
        pass
    return out


def same_faults(paths, folder):
    """PAST_FAULTS 와 같은 고장 주입 설정으로 모은 기록만 (설정을 모르는 기록은 뺌)."""
    if PAST_FAULTS == "all":
        return list(paths)
    fb = faults_by_episode(folder)
    return [p for p in paths if fb.get(Path(p).name) == PAST_FAULTS]


def local_past(exclude, folder, limit):
    """로컬 에피소드 중 이미 배운(used) · 탐색(greedy 아님) · 이어서 쓰는 점수 규칙 기록, 오래된 것부터 최근 limit 개."""
    linked = getattr(points, "LINKED", (points.VERSION,))
    out, skip = [], {Path(p).resolve() for p in exclude}
    for j in sorted(Path(folder).glob("ep_*.json")):
        p = j.with_suffix(".pt")
        if p.resolve() in skip or not p.is_file():
            continue
        try:
            d = json.loads(j.read_text())
        except (OSError, json.JSONDecodeError):
            continue
        if d.get("used") and not d.get("greedy") and d.get("score_version") in linked and d.get("points"):
            out.append(p)
    return out[-limit:] if limit > 0 else []


@functools.lru_cache(maxsize=4096)
def _combo_key(path):
    try:
        return tuple(sorted(torch.load(path, map_location="cpu", weights_only=True).get("items") or [])) or None
    except Exception:
        return None


def combo_key(path):
    return _combo_key(str(path))


def combo_baselines(new_paths, past_items):
    """새 에포크마다 선택별 같은 조합의 지난 평균 점수(할인 합). past_items: [(조합, steps)]. 없으면 None."""
    hist = {}
    for key, steps in past_items:
        if key:
            hist.setdefault(key, []).append(episode_returns(steps))
    out = []
    for p in new_paths:
        rets = hist.get(combo_key(p)) or []
        if len(rets) < COMBO_MIN:
            out.append(None)
            continue
        n = max(len(r) for r in rets)
        base = []
        for k in range(n):
            vals = [float(r[k]) for r in rets if len(r) > k]
            base.append(sum(vals) / len(vals) if len(vals) >= COMBO_MIN else None)
        out.append(base)
    return out


WARMUP_UPDATES = int(os.environ.get("WARMUP_UPDATES", "1"))   # 점수 규칙이 바뀐 뒤 가치망만 맞추는 갱신 수
WARMUP_FITS = 3                                                 # 그때 fit_critic 을 이만큼 더


def critic_error(policy, episodes):
    """가치망 오차 (평균 제곱). 가치망만 맞춘 갱신에서 기록용."""
    rows = [(s, g) for e in episodes for s, g in zip(e, episode_returns(e))]
    with torch.no_grad():
        return float(torch.stack([(policy.distributions(s[0], selected=s[1])[3] - g) ** 2 for s, g in rows]).mean())


def fit_critic(policy, opt, episodes):
    """가치망만: 지난 기록까지 합쳐 실제 점수를 배운다 (조합이 바뀌어도 기준이 맞게)."""
    rows = [(s, g) for e in episodes for s, g in zip(e, episode_returns(e))]
    for _ in range(FIT_CRITIC):
        err = torch.stack([(policy.distributions(s[0], selected=s[1])[3] - g) ** 2 for s, g in rows]).mean()
        opt.zero_grad()
        err.backward()
        torch.nn.utils.clip_grad_norm_(value_parameters(policy), .5)
        for p in policy_parameters(policy):
            p.grad = None
        opt.step()


def batch_update(args):
    torch.set_num_threads(1)
    ckpt = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    policy = TwoPolicy()
    had_critic = load_state(policy, ckpt["model"])
    loaded = [steps_of(p) for p in args.episodes]
    episodes, failed, weight = [e for e, *_ in loaded], [x[1] for x in loaded], [x[2] for x in loaded]
    order_only, logp_a = [x[3]["order_only_steps"] for x in loaded], [x[3]["logp_a"] for x in loaded]
    weight = [x[3]["weights"] for x in loaded]                # 선택마다 학습 가중치
    folder = Path(args.episodes[0]).parent
    every_local = same_faults(local_past(list(args.episodes) + list(args.past), folder, 100000), folder)   # 같은 조건 기록 전부
    local = every_local[-max(PAST_LOCAL, REPLAY):]
    past_paths = [p for p in args.past if p not in args.episodes] + local[-PAST_LOCAL:]
    past_full = [(p, steps_of(p)) for p in past_paths]
    past = [x[:2] for _, x in past_full]                       # 지난 학습 기록 (DB + 로컬, ①)
    combo_hist = [(combo_key(p), steps_of(p)[0]) for p in every_local] if COMBO_BASELINE else []   # A: 같은 조건 기록 전부로 조합 평균
    baseline = combo_baselines(args.episodes, combo_hist) if COMBO_BASELINE else None
    flat = [g for e in episodes for g in episode_returns(e)]
    mean = sum(flat) / len(flat)
    fresh = not had_critic or ckpt.get("reward") not in getattr(points, "LINKED", (points.VERSION,)) or ckpt.get("critic_scale") != CRITIC_SCALE   # 점수 규칙 · 가치망 방식이 다르면 새로
    if fresh:
        n_items = sum(len(s[0]) for e in episodes for s in e) / max(1, sum(len(e) for e in episodes))
        reset_critic(policy, mean / max(1.0, n_items))                  # 물건 1개당 값으로 시작
    order_head = {id(p) for p in policy.actor_a.parameters()}
    opt = torch.optim.Adam([{"params": [p for p in policy_parameters(policy) if id(p) not in order_head], "lr": POLICY_LR},
                            {"params": list(policy.actor_a.parameters()), "lr": POLICY_LR * ORDER_LR_MULT},
                            {"params": value_parameters(policy), "lr": 1e-3}])
    opt_path = args.checkpoint.with_name("real_rl_optimizer.pt")
    if opt_path.is_file() and not fresh and ckpt.get("real_updates"):
        try:
            opt.load_state_dict(torch.load(opt_path, map_location="cpu", weights_only=True))
        except (ValueError, KeyError):                        # 묶음 수가 바뀐 예전 상태 (순서 정책 학습률 분리 전) → 새로
            print("  최적화 상태 묶음이 달라 새로 시작", file=sys.stderr)
        for g, lr in zip(opt.param_groups, (POLICY_LR, POLICY_LR * ORDER_LR_MULT, 1e-3)):
            g["lr"] = lr

    def logps():
        with torch.no_grad():
            return [[float(a.log_prob(s[1]) + b.log_prob(s[2])) for s in e
                     for a, b, _, _ in [policy.distributions(s[0], selected=s[1])]] for e in episodes]
    before, stats0 = logps(), step_stats(policy, episodes)
    fit_critic(policy, opt, [e for e, _ in past] + episodes)
    done = 0 if fresh else int(ckpt.get("score_updates", 0))       # 이 점수 규칙으로 한 갱신 수 (점수 규칙이 바뀌면 0 부터)
    ent = entropy_weight(done)
    warm = done < WARMUP_UPDATES
    kl = max(TARGET_KL_EARLY, TARGET_KL) if done - WARMUP_UPDATES < KL_EARLY_UPDATES else TARGET_KL
    replayed, replayed_paths = 0, []
    auto_path = args.checkpoint.with_name("replay_auto.json")
    auto = auto_state(auto_path) if REPLAY_AUTO else None
    rw = auto["weight"] if auto else REPLAY_WEIGHT              # 이번 갱신의 지난 기록 몫
    use_replay = REPLAY > 0 and rw > 0
    if warm:
        # 2026-12-02: 점수 규칙이 바뀐 뒤 처음 몇 번은 가치망만 맞춘다 (가치망 오차가 큰 채로 정책을 움직이면 흔들림)
        for _ in range(WARMUP_FITS):
            fit_critic(policy, opt, [e for e, _ in past] + episodes)
        loss, value_loss = 0.0, critic_error(policy, episodes)
    else:
        tr_e, tr_f, tr_w, tr_o, tr_l = list(episodes), list(failed), list(weight), list(order_only), list(logp_a)
        tr_b = list(baseline) if baseline else None
        if use_replay:                                          # ② 최근 로컬 기록 중 지금 정책과 가까운 것만 정책 갱신에 같이
            recent = {p for p in local[-REPLAY:]}
            for p, x in past_full:
                if p not in recent:
                    continue
                try:
                    uses = int(json.loads(p.with_suffix(".json").read_text()).get("replay_uses", 0))
                except (OSError, json.JSONDecodeError, ValueError):
                    continue
                if uses >= REPLAY_MAX_USES:
                    continue
                steps = x[0]
                with torch.no_grad():
                    d = sum(abs(float(a.log_prob(s[1]) + b.log_prob(s[2])) - float(s[3]))
                            for s in steps for a, b, _, _ in [policy.distributions(s[0], selected=s[1])]) / max(1, len(steps))
                if d > REPLAY_MAX_DRIFT:
                    continue
                tr_e.append(steps); tr_f.append(x[1]); tr_w.append(x[3]["weights"]); tr_o.append(x[3]["order_only_steps"])
                tr_l.append(x[3]["logp_a"])
                if tr_b is not None:
                    tr_b.append(combo_baselines([p], [(k, st) for (k, st), q in zip(combo_hist, every_local) if q != p])[0])
                replayed_paths.append(p)
                replayed += 1
        loss, value_loss = update(policy, opt, tr_e, epochs=EPOCHS, recompute=True, normalize=True, min_std=MIN_STD, critic_epochs=20,
                                  entropy_weight=ent, failed=tr_f, target_kl=kl, push_failed=200, weight=tr_w,
                                  order_only=tr_o, logp_a=tr_l, baseline=tr_b,
                                  replay_from=len(episodes), replay_weight=rw)
    old_failed = [s for e, f in past for s, z in zip(e, f) if z]
    if old_failed and not warm:                                            # 예전에 실패한 선택이 다시 오르지 않게, 이번 실패도 함께
        now_failed = [s for e, f in zip(episodes, failed) for s, z in zip(e, f) if z]
        lower_failed(policy, opt, old_failed + now_failed, KEEP_FAILED)
    after, stats1 = logps(), step_stats(policy, episodes)
    if not all(torch.isfinite(p).all() for p in policy.parameters()):
        sys.exit("갱신한 값이 유한하지 않아 저장하지 않음")
    save({**ckpt, "model": policy.state_dict(), "reward": points.VERSION, "real_updates": int(ckpt.get("real_updates", 0)) + 1, "score_updates": done + 1,
          "critic_scale": CRITIC_SCALE},
         args.checkpoint)
    save(opt.state_dict(), opt_path)
    for p in args.episodes:
        j = p.with_suffix(".json")
        save_json({**json.loads(j.read_text()), "used": True}, j)
    for p in replayed_paths:                                   # ② 다시 쓴 횟수
        j = p.with_suffix(".json")
        d = json.loads(j.read_text())
        save_json({**d, "replay_uses": int(d.get("replay_uses", 0)) + 1}, j)
    decision = ""
    if auto is not None and not warm:                          # ② 자동 조절: 이번 갱신을 기록하고 판단
        auto["hist"].append({"e0": round(stats0[0], 4), "e1": round(stats1[0], 4), "vl": round(value_loss, 4), "w": rw,
                             "replayed": replayed})
        auto["hist"] = auto["hist"][-60:]
        auto["since"] = min(auto.get("since", 0), len(auto["hist"]))
        why = replay_problem(auto["hist"], auto["since"]) if rw > 0 else None
        if why:
            nxt = AUTO_STEPS[min(AUTO_STEPS.index(rw) + 1, len(AUTO_STEPS) - 1)]
            decision = f"② 지난 기록 몫 {rw} → {nxt}: {why}"
            auto["weight"], auto["since"] = nxt, len(auto["hist"])
            auto["log"] = (auto.get("log") or [])[-20:] + [decision]
        save_json(auto, auto_path)
    change = [[round(y - x, 5) for x, y in zip(b, a)] for b, a in zip(before, after)]
    bad = [c for cs, fs in zip(change, failed) for c, f in zip(cs, fs) if f]
    print(json.dumps({"episodes": len(episodes), "loss": round(loss, 4), "value_loss": round(value_loss, 4), "critic_reset": fresh, "warmup": warm, "target_kl": kl, "order_lr_mult": ORDER_LR_MULT,
                      "mean_return": round(mean, 3), "entropy": [round(stats0[0], 4), round(stats1[0], 4)],
                      "entropy_uniform": round(stats1[1], 4), "times_uniform": [round(stats0[2], 3), round(stats1[2], 3)],
                      "logp_change": change, "failed_up": sum(c > 0 for c in bad), "failed_steps": len(bad), "external": sum(w < 1 for ws in weight for w in ws), "order_only": sum(map(sum, order_only)), "entropy_weight": ent, **metrics(args.episodes), "external_weight": [w for ws in weight for w in ws if w < 1], "past": len(past), "past_local": len(local[-PAST_LOCAL:]), "past_failed": len(old_failed),
                      "past_faults": PAST_FAULTS, "ppo_epochs": EPOCHS, "replayed": replayed, "replay_weight": rw if use_replay else 0.0, "replay_auto": decision or ("자동" if auto else "직접 지정"),
                      "combo_baseline": sum(b is not None for b in (baseline or [])),
                      "best": best_positions(policy, episodes[-1])}))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("record")
    s.add_argument("--episode", type=Path, required=True)
    s.add_argument("--result", type=Path, required=True)
    s = sub.add_parser("update")
    s.add_argument("--checkpoint", type=Path, required=True)
    s.add_argument("--past", type=Path, nargs="*", default=[], help="지난 학습 기록 (DB 에서 꺼낸 것)")
    s.add_argument("episodes", type=Path, nargs="+")
    args = ap.parse_args()
    return record(args) if args.cmd == "record" else batch_update(args)


if __name__ == "__main__":
    main()
