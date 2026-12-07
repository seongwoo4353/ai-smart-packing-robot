#!/usr/bin/env python3
"""실제 로봇 강화학습: 1 에포크 = YOLO 검출 → 정책이 자리 선택 → 팝업 [네] → 로봇 적재 → CV 결과 기록. 10 에포크를 모아 PPO 를 한 번 갱신.

기본 10 에포크. 끝나면 다음 10 에포크를 이어서 할지 묻는다. 터미널 1 에 rl 이 켜져 있어야 한다.
"""
import argparse
import ast
import hashlib
import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from packing_interfaces.action import Pack
from packing_interfaces.msg import PackingPlan
from rcl_interfaces.msg import Log
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[2] / "ws/src/perception"),
                str(Path(__file__).resolve().parents[2] / "ws/src/packing_planner")]
import epoch_view                                              # noqa: E402
import rl_db                                                   # noqa: E402
from perception.table_view import reach_problem                # noqa: E402
from packing_planner import phase2_reward as points           # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
TEST, RUNS = ROOT / "demo/test", ROOT / "demo/runs"
AFTER = RUNS / "yolo_after.json"
DET, LOG = RUNS / "yolo_detections.json", RUNS / "loop_log.jsonl"
GOING = {"BOX_SELECTED", "ITEMS_LEFT", "BOX_FULL", "HIDDEN_FOUND", "HIDDEN_NO_SPACE"}     # 주문이 아직 진행 중
OK_END = {"NO_VOICE_ORDER", "ORDER_DONE", "PPO_PREVIEW", "USER_CANCELLED"}                                  # 다음 바퀴로 가도 되는 끝


# 실패로 배우는 끝. UNREACHABLE 처럼 로봇이 움직이기 전에 끝난 것은 배우지 않는다 (정책이 고른 자리의 결과가 아님)
ROBOT_FAIL = {"VERIFY_RETRY_EXCEEDED", "RETRY_EXCEEDED", "GRASP_FAILED", "OUT_OF_REACH", "IK_FAILED", "COLLISION",
              "PLACE_OFFSET", "UNSUPPORTED"}
UNSEEN_END, STOP_END = {"VERIFY_FAILED"}, {"ORDER_CANCELLED"}
MAX_STOPS, MAX_UNSEEN = 2, 3                                   # 강제 종료 (phase2_reward.py 와 같음)
REACH_MM = (200.0, 715.0)                                      # planner.yaml motion.reach_*_mm
NAME = {"OREO_original": "오레오", "jelly_red": "마이쮸", "peppero_almond": "빼빼로", "Diget": "다이제", "chocoss": "초코송이",
        "chocob": "초코비", "chocopick": "초코픽"}
PID = {"빼빼로": "P001", "오레오": "P002", "마이쮸": "P003", "다이제": "P004", "초코송이": "P005", "초코비": "P006", "초코픽": "P007"}
# 조합은 combos.py 가 자동으로 만든다 (에포크마다 다름, 평가 조합은 학습에 안 씀).
PRODUCT = {c: PID[n] for c, n in NAME.items()}
STUCK_N = 15.0                                                 # 놓는 동안 옆으로 미는 힘이 이보다 크면 걸린 것으로 봄 [제안: 실물 확인]
PRODUCTS = "all"                     # Phase 2 상품 7종
EVAL_COMBO = "오레오:1,마이쮸:2"
CAMERA_DIR = RUNS / "camera"                                 # 시뮬 사진 · 상자 격자 (실제 로봇 사진과 섞이지 않게)


def parse_combos(text):
    return [{k.strip(): int(v) for k, v in (x.split(":") for x in c.split(","))} for c in text.split("/") if c.strip()]


def combo_text(c):
    return " + ".join(f"{k} {v}개" for k, v in c.items())


def scene_problems(objects, combo):
    """주문하기 전에 확인: 조합이 맞는지, 집을 자리가 로봇 범위 안인지."""
    out, have = [], {}
    for o in objects:
        name = NAME.get(o["class_name"], o["class_name"])
        have[name] = have.get(name, 0) + 1
        x, y = (v * 1000 for v in o["position_m"][:2])
        why = reach_problem(x, y, *REACH_MM)
        if why:
            out.append(f"{name} ({x:.0f}, {y:.0f}): {why}")
    if combo and have != combo:
        out.append(f"물건이 조합과 다름: 놓인 것 {combo_text(have)} / 이번 조합 {combo_text(combo)}")
    return out


def pose_of(o):
    q = o["quat_xyzw"]
    return (o["position_m"][0] * 1000, o["position_m"][1] * 1000, math.degrees(2 * math.atan2(q[2], q[3])))


def scene_shift(first, now):
    """비교(평가)용: 처음 놓은 자리 · 각도와 다른 물건."""
    out = []
    left = list(now)
    for a in first:
        same = [b for b in left if b["class_name"] == a["class_name"]]
        if not same:
            out.append(f"{a['class_name']} 없음")
            continue
        (x, y, yaw) = pose_of(a)
        b = min(same, key=lambda o: math.hypot(pose_of(o)[0] - x, pose_of(o)[1] - y))
        left.remove(b)
        (u, v, w) = pose_of(b)
        turn = abs((w - yaw + 90) % 180 - 90)
        if math.hypot(u - x, v - y) > 15 or turn > 10:
            out.append(f"{NAME.get(a['class_name'], a['class_name'])}: {math.hypot(u - x, v - y):.0f} mm, {turn:.0f}° 다름 "
                       f"→ ({x:.0f}, {y:.0f}) {yaw:.0f}° 로")
    return out


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:12]


def choose_combos(args):
    """에포크마다 쓸 조합. 자동이면 담을 수 있는 조합만, 평가용은 학습에 나오지 않는 조합."""
    if args.combos:
        return parse_combos(EVAL_COMBO if args.eval else args.combos)
    out = subprocess.run([args.python, str(TEST / "combos.py"), "--products", args.products, "--min-items", str(args.min_items), "--max-items", str(args.max_items), "--max-each", str(args.max_each), *(["--no-partial"] if args.no_partial else []),
                          "--seed", str(args.combo_seed)], capture_output=True, text=True)
    if out.returncode:
        sys.exit("조합을 못 만듦: " + (out.stderr.strip().splitlines() or ["?"])[-1])
    d = json.loads(out.stdout.strip().splitlines()[-1])
    print(f"학습 조합 {len(d['train'])}가지 (에포크마다 바꿈) · 평가 조합 {len(d['eval'])}가지 (학습에 안 씀) · "
          f"그중 상자에 다 안 들어가 일부만 담는 것 {len(d.get('partial', []))}가지 · 작업대에 못 놓아 뺀 것 {len(d['dropped'])}가지")
    picked = d["eval"] if args.eval else d["train"]
    if not picked:
        sys.exit("쓸 수 있는 조합이 없습니다 (--products · --min-items · --max-items 를 바꾸세요)")
    return picked


def number(text):
    try:
        return max(0.0, float(text))
    except ValueError:
        return 0.0


LEARN_FILES = ("ws/src/packing_planner/packing_planner/phase2_reward.py", "ws/src/packing_planner/packing_planner/phase2_ppo.py",
               "ws/src/packing_planner/packing_planner/phase2.py", "ws/src/packing_planner/packing_planner/phase2_plan.py",
               "ws/src/packing_planner/packing_planner/phase2_baseline.py", "demo/test/real_rl_update.py",
               "ws/src/mujoco_sim/config/robot_sim.yaml",
               # 동작 · 시뮬 물리도 결과를 바꿈 (2026-12-02): 벽 넘기 · 집기 · 고장 주입 · 장면
               "ws/src/robot_control/robot_control/pack_plan.py", "ws/src/robot_control/robot_control/motion_steps.py",
               "ws/src/robot_control/robot_control/grasp_geometry.py", "ws/src/mujoco_sim/mujoco_sim/world.py",
               "ws/src/mujoco_sim/mujoco_sim/sim_node.py", "ws/src/mujoco_sim/mujoco_sim/faults.py",
               "ws/src/mujoco_sim/mujoco_sim/scene.py", "ws/src/mujoco_sim/mujoco_sim/layout.py",
               "ws/src/mujoco_sim/mujoco_sim/truth_detector.py")


def code_id():
    """학습 결과에 영향을 주는 코드 번호 (2026-12-02): 점수 규칙 · PPO · 계획 · 갱신 · 시뮬 설정만.
    주석 · 설명글은 빼고 내용(파이썬 구문 트리, YAML 값)으로 계산해서 주석만 고쳐도 번호가 바뀌지 않는다."""
    import yaml
    h = hashlib.sha256()
    for rel in LEARN_FILES:
        p = ROOT / rel
        if not p.is_file():
            continue
        text = p.read_text(encoding="utf-8")
        if p.suffix == ".py":
            tree = ast.parse(text)
            for node in ast.walk(tree):                   # 설명글(docstring) 제거
                body = getattr(node, "body", None)
                if isinstance(body, list) and body and isinstance(body[0], ast.Expr) and isinstance(getattr(body[0], "value", None), ast.Constant) \
                        and isinstance(body[0].value.value, str):
                    node.body = body[1:] or [ast.Pass()]
            text = ast.dump(tree)
        else:
            text = json.dumps(yaml.safe_load(text), sort_keys=True, ensure_ascii=False)
        h.update(rel.encode() + text.encode())
    return h.hexdigest()[:12]


def guess_grasp(product, before, after):
    """실패한 물건이 제자리에 있으면 아예 못 잡음, 옮겨졌거나 없으면 잡았다 놓침 (카메라로 추정, 사람이 확인)."""
    a = [pose_of(o) for o in before if o["class_name"] == product]
    b = [pose_of(o) for o in after if o["class_name"] == product]
    if not a:
        return None
    if len(b) < len(a):
        return "dropped"

    def near(p):
        return any(math.hypot(q[0] - p[0], q[1] - p[1]) < 10 and abs((q[2] - p[2] + 90) % 180 - 90) < 10 for q in b)
    return "missed" if all(near(p) for p in a) else "dropped"


def newest_photo(since):
    files = [p for p in CAMERA_DIR.glob("*.jpg") if p.stat().st_mtime >= since]
    return str(max(files, key=lambda p: p.stat().st_mtime)) if files else ""


def ask_result(end, fail, guess=None, stuck=None):
    """카메라 · 그리퍼로 알 수 없는 것만 사람이 적는다 (RG2 닫은 폭은 0 으로 읽혀 구분할 수 없음)."""
    if fail:
        names = {"missed": "아예 못 잡음", "dropped": "잡았다 놓침"}
        a = input("  실패 종류: 1 아예 못 잡음  2 잡았다 놓침  3 찌부러짐  0 모름  "
                  f"(Enter = {'카메라 추정: ' + names[guess] if guess else '모름'}): ").strip()
        grasp = {"1": "missed", "2": "dropped", "3": "crushed", "0": None}.get(a, guess)
    else:
        a = input("  찌부러진 물건이 있으면 순서 번호 (없으면 Enter): ").strip()
        grasp = int(a) if a.isdigit() else None
    a = input(f"  상자에 걸린 시간 초 (Enter = {f'힘 센서 {stuck:.1f}' if stuck else 0}): ").strip()
    return grasp, number(a) if a else float(stuck or 0)


def box_data(order_id, instance_id):
    p = CAMERA_DIR / f"box_{order_id}_{instance_id}.json".replace("/", "-")
    return json.loads(p.read_text()) if p.is_file() else None


def skipped_outcomes(plan, codes, tail, rec, orders):
    """ITEM_LOADED · ITEM_SKIPPED 알림을 계획 순서에 맞춰 물건별 결과로. 건너뛴 물건은 실패 (시뮬은 정답으로 종류를 가림),
    받쳐 줄 물건이 없어 시도도 안 한 물건은 외부 원인(skipped, 가중치 0). 마지막에 실패로 끝났으면 그 결과(tail 의 마지막)를 붙인다."""
    seq = [c for c in codes if c in ("ITEM_LOADED", "ITEM_SKIPPED", "ITEM_NOT_TRIED")]
    items, out = plan["items"], []
    for k, code in enumerate(seq[:len(items)]):
        if code == "ITEM_LOADED":
            out.append({"loaded": True})
            continue
        if code == "ITEM_NOT_TRIED":                          # 받쳐 줄 물건이 없어 시도 안 함: 정책 탓 아님, 배우지 않음
            out.append({"loaded": False, "cause": "external", "faults": ["skipped"]})
            continue
        pid = items[k]["product_id"]
        o = {"loaded": False, "cause": "external", "grasp": "missed"}
        if orders.sim:                                        # 시뮬은 정답으로 못 잡음 · 놓침 · 넘어뜨림을 가림
            guess, faults = truth_grasp(pid, rec.get("truth_start"), orders.truth())
            o.update(grasp=guess or "missed", faults=faults)
        out.append(o)
    if tail and points.failed(tail[-1]) and len(out) < len(items):
        out.append(tail[-1])
    if out:
        out[-1].setdefault("stuck_s", (tail[-1] if tail else {}).get("stuck_s"))
    return out


def tag_products(outcomes, pcodes, plan):
    """outcomes[k] 에 product_id 와 retries 를 붙인다. 결과가 난 순서 = ITEM_LOADED · SKIPPED · NOT_TRIED 알림 순서,
    끝까지 결과가 안 난 마지막 물건은 마지막 ITEM_RELOAD 의 상품 또는 계획에서 아직 결과가 없는 첫 상품.
    real_rl_update.score 가 이 상품 ID 로 첫 계획(에피소드)의 선택 순서에 맞춰 다시 줄 세운다."""
    done = [p for c, p in pcodes if c in ("ITEM_LOADED", "ITEM_SKIPPED", "ITEM_NOT_TRIED")]
    reload = [p for c, p in pcodes if c == "ITEM_RELOAD" and p]
    left = [i["product_id"] for i in (plan or {}).get("items", []) if i["product_id"] not in done]
    for k, o in enumerate(outcomes):
        pid = done[k] if k < len(done) and done[k] else ""
        if not pid and k == len(done):
            pid = reload[-1] if reload and reload[-1] not in done else (left[0] if left else "")
        if pid:
            o["product_id"] = pid
            n = sum(1 for c, p in pcodes if c == "ITEM_RELOAD" and p == pid)
            if n:
                o["retries"] = n
    return outcomes


def retries_per_item(codes):
    """알림 순서로 물건마다 다시 집기(ITEM_RELOAD) 횟수. 마지막 값은 끝까지 결과가 안 난 물건 몫."""
    out, n = [], 0
    for c in codes:
        if c == "ITEM_RELOAD":
            n += 1
        elif c in ("ITEM_LOADED", "ITEM_SKIPPED", "ITEM_NOT_TRIED"):
            out.append(n)
            n = 0
    return out + [n]


def outcomes_of(ids, loaded, end, asked, counts):
    """물건마다 실제 결과. 실패한 물건 뒤는 시도하지 않아 넣지 않는다."""
    grasp, stuck = asked
    out = [{"loaded": True} for _ in ids[:loaded]]
    fail = end != "ORDER_DONE" and loaded < len(ids)
    if fail:
        o = {"loaded": False, "grasp": grasp if isinstance(grasp, str) else None}
        if end in UNSEEN_END and not o["grasp"]:
            o["unseen"] = 1
            counts["unseen"] += 1
            o["forced"] = counts["unseen"] >= MAX_UNSEEN
        if end in STOP_END:
            o["stopped"] = True
            counts["stop"] += 1
            o["forced"] = o.get("forced", False) or counts["stop"] >= MAX_STOPS
        out.append(o)
    elif isinstance(grasp, int) and 1 <= grasp <= len(out):
        out[grasp - 1]["grasp"] = "crushed"
    if out:
        out[-1]["stuck_s"] = stuck
    return out


TIP_DEG = 15.0          # 작업대에 남은 물건이 이보다 기울었거나 옆으로 누우면 '집다가 넘어뜨림' (2026-12-02)


def tipped(truth):
    """시뮬 정답: 작업대에 남은 물건이 기울었거나 넘어졌으면 ["tipped"]. 키 큰 물건을 집다가 돌리거나 옆 물건을 친 경우로,
    집는 방법(정책이 고르지 않음) 탓이라 외부 원인으로 본다 (phase2_reward.EXTERNAL_WEIGHT["tipped"])."""
    bad = [t for t in truth or [] if not t.get("in_box") and (t.get("tilt_deg", 0) > TIP_DEG or t.get("up_axis", "z") != "z")]
    return ["tipped"] if bad else []


def truth_grasp(pid, start, now):
    """시뮬 정답으로 실패한 물건이 어떻게 됐는지 → (집기 결과, 외부 원인 목록).
    상자 안에 있음 = 담겼는데 CV 가 못 봄 (cv_miss) / 제자리 그대로 = 못 잡음 (missed) /
    기울거나 누움 = 집다가 넘어뜨림 (dropped + tipped) / 그 밖에 옮겨짐 = 잡았다 놓침 (dropped)."""
    def pick(rows):
        return [r for r in rows or [] if r.get("product_id") == pid and r.get("base_mm")]
    s, n = pick(start), pick(now)
    if not n:
        return "dropped", []
    if any(r.get("in_box") for r in n):
        return None, ["cv_miss"]
    if any(r.get("tilt_deg", 0) > TIP_DEG or r.get("up_axis", "z") != "z" for r in n):
        return "dropped", ["tipped"]
    if s and min(math.hypot(a["base_mm"][0] - b["base_mm"][0], a["base_mm"][1] - b["base_mm"][1]) for a in s for b in n) < 15:
        return "missed", []
    return "dropped", []


def cv_result(order_id, ids, outcomes, plan, folder):
    """상자 위 사진(BOX_POSE=auto 일 때만 있음) → 평평함, 바닥 칸 증가(J5), 계획과의 겹침."""
    cells, gains, counts, last = 0, [], [], None
    most = max(1.0, min(plan["inner"][0] * plan["inner"][1], sum(i["size"][0] * i["size"][1] for i in plan["items"])) / 25.0)
    by_pid = {i["product_id"]: i for i in plan["items"]}
    spots = []
    for k, o in enumerate(outcomes):
        it = by_pid.get(o.get("product_id")) or (plan["items"][k] if k < len(plan["items"]) else None)
        d = box_data(order_id, it["id"] if it else ids[k])
        if d is None:
            gains.append(None)
            counts.append(None)
            continue
        if o["loaded"]:
            o["flat"] = d.get("flat")
        grid = epoch_view.cv_grid(d)
        now = int(epoch_view.filled(grid).sum())   # 상자 쪽 관찰 자세에서 찍은 깊이 → 5 mm 격자 → 채움 판정 (epoch_view)
        spots.append(epoch_view.spot_filled(grid, it, plan["inner"]) if (o["loaded"] and it) else None)   # 계획 자리에 실제로 있는지 (구름 · 밀림)
        gains.append((now - cells) / most)
        counts.append(now - cells)                            # 5 mm 칸 수 증가 (점수: phase2_reward.floor_points)
        cells, last = now, d
    if last is None:
        return {}
    out = {"floor_gain": gains, "floor_cells": counts, "cv_cells": cells, "spot": spots}
    try:
        out.update(epoch_view.save_final(folder, plan, last, sum(o["loaded"] for o in outcomes)))
    except Exception as e:
        print(f"  결과 그림 저장 실패: {e}")
    return out


def step(title):
    print(f"\n-- {title}", flush=True)


def episodes():
    return sorted((RUNS / "episodes").glob("ep_*.pt"))


def pending():
    """결과는 나왔지만 아직 갱신에 쓰지 않은 에포크 (다시 켜도 이어서 모은다)."""
    return [p for p in episodes() if p.with_suffix(".json").is_file() and not (d := json.loads(p.with_suffix(".json").read_text()))["used"]
            and not d.get("greedy") and d.get("score_version")]


MIN_SUCCESS, MAX_COLLECT = 3, 30     # 갱신 묶음에 실패 없이 끝난 에포크가 3개 미만이면 더 모음 (최대 30 에포크, 2026-12-02)


def ready_to_update(n, epochs):
    """갱신해도 되는지: 정한 에포크 수가 찼고, 실패 없이 끝난 에포크가 MIN_SUCCESS 개 이상 (또는 MAX_COLLECT 개까지 모았음)."""
    if n < epochs:
        return False
    if n >= max(epochs, MAX_COLLECT):
        return True
    ok = 0
    for p in pending():
        d = json.loads(p.with_suffix(".json").read_text())
        ok += bool(d.get("points")) and min(d["points"]) >= 0
    if ok < MIN_SUCCESS and n == epochs:
        print(f"  갱신 미룸: 실패 없이 끝난 에포크 {ok}개 (< {MIN_SUCCESS}) → 최대 {MAX_COLLECT} 에포크까지 더 모읍니다")
    return ok >= MIN_SUCCESS


def batch_update(args):
    """모은 에포크의 평균을 빼고 PPO 를 한 번 갱신."""
    eps = pending()
    step(f"모은 {len(eps)} 에포크로 강화학습 갱신")
    first = json.loads(eps[0].with_suffix(".json").read_text())
    past = rl_db.past_episodes(args.db, args.source, first["objective"], first["score_version"], code=args.code)
    print(f"  DB 에서 꺼낸 지난 기록 {len(past)}개 (가치망 · 실패 기억에만 씀)")
    old_model = sha(args.checkpoint)
    out = subprocess.run([args.python, str(TEST / "real_rl_update.py"), "update", "--checkpoint", str(args.checkpoint),
                          "--past", *map(str, past), "--", *map(str, eps)], capture_output=True, text=True)
    if out.returncode:
        print("  갱신 실패: " + (out.stderr.strip().splitlines() or ["?"])[-1])
        return False
    d = json.loads(out.stdout.strip().splitlines()[-1])
    saved = rl_db.save_update(args.db, d, eps, args.checkpoint, old_model, args.source)
    print("  갱신 기록과 모델을 DB(RLUpdate)에 저장" if saved else "  갱신 기록은 이 컴퓨터에 남김 (나중에 rl_db.py sync)")
    with (RUNS / "update_log.jsonl").open("a") as f:
        f.write(json.dumps({"time": time.strftime("%Y-%m-%d %H:%M:%S"), **d}) + "\n")
    print(f"  loss {d['loss']} · 가치망 오차 {d['value_loss']} · 평균 점수 {d['mean_return']}{' · 가치망 새로 시작' if d['critic_reset'] else ''}")
    print(f"  엔트로피 {d['entropy'][0]} → {d['entropy'][1]} (무작위 {d['entropy_uniform']}) · 고른 확률 무작위의 "
          f"{d['times_uniform'][0]}배 → {d['times_uniform'][1]}배")
    print(f"  실패한 선택 {d['failed_steps']}개 중 확률이 오른 것 {d['failed_up']}개 · 선택별 변화(로그) {d['logp_change']}")
    if "replayed" in d:                                   # 2026-12-03 v6: 조합 기준 · 로컬 지난 기록 · ② 다시 쓰기
        print(f"  지난 기록 {d.get('past', 0)}개 · 다시 쓴 기록 {d.get('replayed', 0)}개 (몫 {d.get('replay_weight')}) · "
              f"조합 기준 {d.get('combo_baseline', 0)}개 · ② {d.get('replay_auto', '')}")
    print(f"  마지막 에포크 장면에서 지금 가장 좋다고 보는 자리 {d['best']} → 모델 갱신")
    if d["times_uniform"][1] < 1.05:
        print("  ※ 아직 거의 무작위로 고릅니다.")
    return True


def learn(args, before, rec, orders, counts):
    """이번 주문에서 남긴 선택에 로봇 결과를 점수로 기록한다 (갱신은 모아서 한 번)."""
    new = [p for p in episodes() if p not in before]
    end = rec["end"]
    fail = end in ROBOT_FAIL | UNSEEN_END | STOP_END
    if not new:
        return "강화학습 선택 기록 없음 (기존 알고리즘으로 계획했거나 터미널 1 이 rl 이 아님) → 배우지 않음"
    if end != "ORDER_DONE" and not fail:
        return f"로봇 결과 없음 ({end}) → 배우지 않음"
    if end in STOP_END and not rec["loaded"] and input("  로봇이 집기 시작한 뒤에 멈췄나요? (y / 아니면 Enter): ").strip().lower() != "y":
        return "움직이기 전에 멈춤 → 배우지 않음"
    plan, ids = orders.plan, [i["id"] for i in orders.plan["items"]] if orders.plan else []
    if not ids:
        return "계획(/plan/preview)을 못 받음 → 배우지 않음"
    guess, sim_faults = None, []
    if orders.sim and fail and rec["loaded"] < len(ids):       # 시뮬은 정답을 안다 (카메라 추정 대신, 2026-12-02)
        guess, sim_faults = truth_grasp(plan["items"][rec["loaded"]]["product_id"], rec.get("truth_start"), orders.truth())
    elif end == "VERIFY_RETRY_EXCEEDED" and rec["loaded"] < len(ids):      # 관찰 자세 그대로 다시 봐서 추정
        if not subprocess.run([sys.executable, str(TEST / "yolo_capture.py"), "--output", str(AFTER)],
                              stdout=subprocess.DEVNULL).returncode:
            pid = plan["items"][rec["loaded"]]["product_id"]
            cls = next((c for c, p in PRODUCT.items() if p == pid), "")
            guess = guess_grasp(cls, json.loads(DET.read_text())["objects"], json.loads(AFTER.read_text())["objects"])
    elif end == "VERIFY_FAILED" and "상자 안에 안 보임" in orders.end_text:
        guess = "dropped"
    asked = ask_result(end, fail, guess, round(orders.stuck, 1) if orders.watch_force else None)
    outcomes = outcomes_of(ids, min(rec["loaded"], len(ids)), end, asked, counts)
    if {"ITEM_SKIPPED", "ITEM_NOT_TRIED"} & set(orders.codes):                        # 건너뛴 물건이 있으면 알림 순서대로 물건별 결과 (2026-12-02)
        outcomes = skipped_outcomes(plan, orders.codes, outcomes, rec, orders)
    tag_products(outcomes, getattr(orders, "pcodes", []), plan)   # 물건별 결과에 상품 ID · 다시 집기 횟수 (재계획 뒤 순서가 바뀌어도 맞춤)
    if orders.sim and outcomes and points.failed(outcomes[-1]):
        faults = orders.external_fault() + tipped(rec.get("truth")) + sim_faults
        if getattr(orders, "fault_at_place", False):
            outcomes[-1]["at_place"] = True                   # 멈춤 · IK 실패가 놓는 단계에서: 자리도 배움 (real_rl_update)
        outcomes[-1]["cause"] = "external" if faults else "policy"   # 없으면 phase2_reward.cause 가 종류로 정함 → 시뮬은 직접 정함
        if faults:
            outcomes[-1]["faults"] = faults
            print(f"  실패 원인: 시뮬 고장 {faults} → 외부 (점수는 남기고 정책은 벌하지 않음)")
        elif outcomes[-1].get("grasp") or outcomes[-1].get("stopped"):
            outcomes[-1]["cause"] = "external"
            outcomes[-1]["faults"] = []               # 주입 고장 없음 → 놓침 · 떨어뜨림은 순서 정책이 온전히 배움 (phase2_reward.PHYSICS_WEIGHT)
            print("  실패 원인: 주입 고장 없이 집기 실패 → 순서 선택만 온전히 배움 (가중치 1.0)")
    rec.update(grasp_guess=guess, stuck_sensor_s=round(orders.stuck, 1) if orders.watch_force else None)
    cv = cv_result(rec["order_id"], ids, outcomes, plan, rec["folder"])
    result = Path(rec["folder"]) / "result.json"
    result.write_text(json.dumps({"outcomes": outcomes, "cv": cv, "cv_apply": args.cv_apply, "end": end}, ensure_ascii=False, indent=1))
    out = subprocess.run([args.python, str(TEST / "real_rl_update.py"), "record", "--episode", str(new[0]), "--result", str(result)],
                         capture_output=True, text=True)
    if out.returncode:
        return "기록 실패: " + (out.stderr.strip().splitlines() or ["?"])[-1]
    d = json.loads(out.stdout.strip().splitlines()[-1])
    rec.update(d, learned=not d["greedy"], cv=cv, episode=str(new[0]))
    if bool(d["greedy"]) != bool(args.eval):
        rec["learned"] = False
        return "터미널 1 모드가 맞지 않음 (평가는 rl-best, 학습은 rl) → 세지 않음"
    text = " · ".join(f"{p['points']:+.1f}" for p in d["parts"])
    return f"에포크 점수 {d['reward']:+.2f} (물건별 {text}) 기록" + \
        ("" if args.eval else f" ({len(pending())}/{args.epochs}, 다 모이면 한 번에 갱신)")


def history():
    """기록 파일에서 지금까지 배운 에포크 (다시 켜도 이어서 센다)."""
    if not LOG.is_file():
        return []
    return [r for r in (json.loads(x) for x in LOG.read_text().splitlines() if x.strip()) if r.get("learned")]


def summary(recs, title):
    ok = sum(r["end"] == "ORDER_DONE" for r in recs)
    print(f"\n##### {title}: 배운 에포크 {len(recs)}, 성공 {ok}, 실패 {len(recs) - ok}")
    for k, r in enumerate(recs, 1):
        print(f"  {k:2}. {r['time'][5:]}  {'성공' if r['end'] == 'ORDER_DONE' else '실패'}  담김 {r['loaded']}  보상 {r['reward']:+.2f}")
    for combo, (n, ok_n, avg) in rl_db.by_combo([{**r, "score": r["reward"]} for r in recs]).items():
        print(f"     {combo:30} {n}번  성공 {ok_n}  평균 {avg:+.2f}")
    if recs:
        h, w = max(1, len(recs) // 2), [r["reward"] for r in recs]
        print(f"  평균 보상 {sum(w) / len(w):+.2f} (앞 {sum(w[:h]) / h:+.2f} → 뒤 {sum(w[-h:]) / h:+.2f})  기록 {LOG}")


def prune(folder, pattern, keep):
    """시뮬이 만든 사진만 최근 keep 개 남김 (긴 학습에서 디스크가 차지 않게). 점수 · 격자 · 기록은 지우지 않는다."""
    files = sorted(Path(folder).glob(pattern), key=lambda p: p.stat().st_mtime) if Path(folder).is_dir() else []
    for p in files[:max(0, len(files) - keep)]:
        p.unlink(missing_ok=True)


def sim_input(prompt=""):
    """시뮬 자동 실행: 사람이 누를 자리를 대신 답한다 (가상 로봇만. 실제 로봇 폴더에는 없는 기능)."""
    answer = "yes" if "yes" in prompt else "q" if "이어서 하려면" in prompt else ""
    print(f"{prompt}{answer or '(자동)'}", flush=True)
    return answer


class Orders:
    def __init__(self, watch_force=False):
        rclpy.init()
        self.node = rclpy.create_node("yolo_final_loop")
        self.pub = self.node.create_publisher(String, "/order", 10)
        self.node.create_subscription(String, "/alert", self.on_alert, 10)
        self.node.create_subscription(String, "/order", self.on_order, 10)
        self.voice = self.node.create_client(Trigger, "/voice/order")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(PackingPlan, "/plan/preview", self.on_plan, latched)
        self.node.create_subscription(Log, "/rosout", self.on_log, 200)
        self.plan, self.grips, self.end_text, self.sim, self.yes = None, [], "", False, ""
        self.home = self.node.create_client(Trigger, "/perception/home")
        # 걸림 인식(STUCK=auto): 놓는 단계에서 옆 방향 힘이 큰 시간. 읽기만 하지만 로봇 서비스를 쓰므로 기본은 끔
        self.watch_force, self.stuck, self.stage, self.force_wait = watch_force, 0.0, "", None
        self.order_id, self.codes, self.end, self.listening = "", [], None, False
        self.pcodes = []
        if watch_force:
            from dsr_msgs2.srv import GetToolForce
            self.force_type = GetToolForce
            self.force_cli = self.node.create_client(GetToolForce, "/dsr01/dsr_controller2/aux_control/get_tool_force")
            self.node.create_subscription(Pack.Impl.FeedbackMessage, "/pack/_action/feedback", self.on_stage, 10)
            self.node.create_timer(0.2, self.on_force)

    def on_stage(self, msg):
        self.stage = msg.feedback.stage

    def on_force(self):
        if self.stage not in ("pre_place", "place") or not self.order_id or self.end is not None:
            return
        if self.force_wait is not None:
            if not self.force_wait.done():
                return
            r = self.force_wait.result()
            if r is not None and r.success and math.hypot(r.tool_force[0], r.tool_force[1]) > STUCK_N:
                self.stuck += 0.2
        self.force_wait = self.force_cli.call_async(self.force_type.Request(ref=0)) if self.force_cli.service_is_ready() else None

    def external_fault(self):
        """시뮬: 마지막으로 담긴 뒤(= 실패한 물건을 시도하는 동안) 주입된 동작 · 집기 고장이 있었는지."""
        self.spin(0.5)
        hits = [e for e in self.state.get("faults", []) if e["kind"] in ("abort", "ik", "slip") and e["t"] >= self.loaded_at]
        self.fault_at_place = any(e.get("stage") in ("place", "retreat") for e in hits)    # 놓는 중 · 놓은 뒤 = 자리 선택은 실행됨
        return [e["kind"] for e in hits]

    def go_home(self):
        """실패한 에포크 뒤 관찰 자세 → home (관찰 자세가 아니면 움직이지 않음)."""
        if not self.home.wait_for_service(timeout_sec=2.0):
            return "home 서비스 없음"
        fut = self.home.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=60.0)
        return fut.result().message if fut.done() and fut.result() else "응답 없음"


    def on_order(self, msg):
        d = json.loads(msg.data)
        if self.listening and d.get("order_status") == "ok" and d.get("order_id"):
            self.order_id, self.listening = str(d["order_id"]), False
            print(f"  음성 주문: {d.get('raw_text', '')} {d.get('items')}", flush=True)

    def on_plan(self, msg):
        """이번 주문의 처음 계획 (집기 정보 포함)을 기억한다."""
        if not self.order_id or not str(msg.order_id).startswith(self.order_id) or self.plan is not None:
            return
        items = []
        for it in msg.items:
            c, s, p, q = it.placement_min_corner_mm, it.placed_size_mm, it.pick_pose.pose.position, it.pick_pose.pose.orientation
            items.append({"id": it.instance_id, "product_id": it.product_id, "corner": [c.x, c.y, c.z], "size": [s.x, s.y, s.z],
                          "tipped": bool(getattr(it, "tipped", False)),              # 눕힌 배치 (2026-12-02, status 에서 확인)
                          "yaw_in_box": float(it.yaw_in_box_deg),
                          "pick": {"xyz_mm": [round(v * 1000, 1) for v in (p.x, p.y, p.z)],
                                   "yaw_deg": round(math.degrees(2 * math.atan2(q.z, q.w)), 1),
                                   "side": it.grip_axis_on_object, "plan_open_mm": float(it.gripper_open_width_mm),
                                   "plan_grip_mm": float(it.gripper_grip_width_mm)}})
        b = msg.box_inner_mm
        self.plan = {"order_id": str(msg.order_id), "box_id": msg.box_id, "inner": [b.x, b.y, b.z], "method": msg.method, "items": items}

    def start_sim(self):
        """MuJoCo: 물건 놓기 · 정답 상태 받기 · [네] 자동."""
        from packing_interfaces.srv import PlanConfirm
        self.sim, self.state, self.confirm_type = True, {}, PlanConfirm
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, "/sim/state", lambda m: self.state.update(json.loads(m.data)), latched)
        self.spawn_pub = self.node.create_publisher(String, "/sim/spawn", 10)
        self.confirm_cli = self.node.create_client(PlanConfirm, "/plan/confirm")
        self.node.create_timer(1.0, self.auto_yes)

    def auto_yes(self):
        if self.plan is not None and self.end is None and self.yes != self.plan["order_id"] and self.confirm_cli.service_is_ready():
            fut = self.confirm_cli.call_async(self.confirm_type.Request(order_id=self.plan["order_id"], confirm=True))
            oid = self.plan["order_id"]
            fut.add_done_callback(lambda f: setattr(self, "yes", oid) if f.result() and f.result().accepted else None)

    def spin(self, seconds, until=lambda: False):
        t = time.monotonic() + seconds
        while time.monotonic() < t and not until():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return until()

    def remove_items(self, product_ids):
        """가상 작업대에서 이 상품들만 치운다 (YOLO 가 못 본 물건, 2026-12-03)."""
        before = self.state.get("spawn", 0)
        self.spawn_pub.publish(String(data=json.dumps({"remove": sorted(product_ids)})))
        ok = self.spin(15, lambda: self.state.get("spawn", 0) > before)
        self.spin(1.0)
        return ok

    def put_items(self, combo, seed):
        """가상 작업대에 조합대로 물건을 놓는다."""
        self.spin(30, lambda: self.spawn_pub.get_subscription_count() > 0 and "spawn" in self.state)
        for k in range(5):                                # 자리를 못 찾으면 다른 배치로
            before = self.state.get("spawn", 0)
            self.spawn_pub.publish(String(data=json.dumps({"items": {PID[n]: c for n, c in combo.items()}, "seed": seed + 1000 * k})))
            if self.spin(15, lambda: self.state.get("spawn", 0) > before):
                self.spin(1.0)
                return True
        return False

    def truth(self):
        """시뮬 정답: 상자 안에 있는 물건 수 · 기울기 (CV 판정과 비교해 기록만)."""
        self.spin(1.5)
        return [{"product_id": i["product_id"], "in_box": i["in_box"], "tilt_deg": i["tilt_deg"], "box_mm": i.get("box_mm"),
                 "up_axis": i.get("up_axis", "z"), "base_mm": i.get("base_mm")} for i in self.state.get("items", [])]

    def on_log(self, msg):
        if self.order_id and "닫은 폭" in msg.msg:
            self.grips.append(msg.msg.strip()[:120])

    def on_alert(self, msg):
        d = json.loads(msg.data)
        oid, code = str(d.get("order_id") or ""), d.get("code") or d.get("kind")
        if not self.order_id or (oid and not oid.startswith(self.order_id)):
            return
        print(f"  {time.strftime('%H:%M:%S')} [{code}] {d.get('text')}", flush=True)
        self.codes.append(code)
        self.pcodes.append((code, str(d.get("product_id") or "")))   # 물건별 결과를 상품으로 맞추려고 (2026-12-02)
        if code == "ITEM_LOADED":
            self.loaded_at = time.time()                              # 그 뒤에 난 시뮬 고장만 실패 원인으로 본다
        if code == "PPO_PREVIEW" or (d.get("kind") != "manual" and code not in GOING):
            self.end, self.end_text = code, str(d.get("text") or "")

    def wait_end(self, timeout):
        t = time.monotonic() + timeout
        while self.end is None and time.monotonic() < t:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            if self.pub.get_subscription_count() == 0:
                return "NO_PLANNER"
        return self.end or "TIMEOUT"

    def speak(self, timeout, listen_s=90.0):
        """마이크로 주문을 받아 그 주문이 끝날 때까지 기다린다 (터미널 1 을 VOICE=on 으로 켰을 때)."""
        self.order_id, self.codes, self.end, self.listening = "", [], None, True
        self.pcodes = []
        self.plan, self.grips, self.stuck, self.stage = None, [], 0.0, ""
        if not self.voice.wait_for_service(timeout_sec=5.0):
            self.listening = False
            return "NO_VOICE_NODE"
        self.voice.call_async(Trigger.Request())
        print("  말씀하세요 (예: 오레오 하나 포장해 줘)", flush=True)
        t = time.monotonic() + listen_s
        while not self.order_id and time.monotonic() < t:
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.listening = False
        return self.wait_end(timeout) if self.order_id else "NO_VOICE_ORDER"

    def send(self, timeout):
        self.plan, self.grips, self.stuck, self.stage = None, [], 0.0, ""
        self.order_id, self.codes, self.end = time.strftime("LOOP-%Y%m%d-%H%M%S"), [], None
        self.pcodes = []
        self.loaded_at = time.time()
        t = time.monotonic() + 5
        while self.pub.get_subscription_count() == 0 and time.monotonic() < t:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.pub.get_subscription_count() == 0:
            return "NO_PLANNER"
        order = {"order_id": self.order_id, "order_status": "ok", "mode": "simple", "raw_text": "(yolo_final)",
                 "items": [], "conditions": [], "question": ""}          # 비우면 보이는 물건 전부
        self.pub.publish(String(data=json.dumps(order, ensure_ascii=False)))
        t = time.monotonic() + timeout
        while self.end is None and time.monotonic() < t:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            if self.pub.get_subscription_count() == 0:
                return "NO_PLANNER"                                       # 계획 노드가 꺼짐
        return self.end or "TIMEOUT"


def epoch(args, orders, number, combo, counts):
    rec = {"epoch": number, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "loaded": 0, "combo": combo_text(combo) if combo else "",
           "settings": getattr(args, "settings_d", {}), "combo_index": getattr(args, "combo_index", None),
           "model": sha(args.checkpoint), "code": args.code, "objective": "floor_j4", "eval": args.eval}
    t0, wall, before = time.monotonic(), time.time(), set(episodes())
    if orders.sim:
        step("0. 가상 작업대에 물건 놓기")
        # 평가: 조합 번호로 장면 씨앗 고정 (안 센 시도가 있어도 같은 조합 = 같은 장면, 2026-12-02)
        rec["sim_seed"] = args.sim_seed + (args.combo_index if args.eval else len(history()) + args.tries)
        args.tries += 1
        if not orders.put_items(combo, rec["sim_seed"]):
            rec["end"] = "SCENE_NOT_READY"
            return rec
    step("1. YOLO 검출 (로봇이 관찰 자세로 이동)")
    if subprocess.run([sys.executable, str(TEST / "yolo_capture.py"), "--output", str(DET)]).returncode:
        rec["end"] = "DETECT_FAILED"
        return rec
    objects = json.loads(DET.read_text())["objects"]
    rec["detected"] = [o["class_name"] for o in objects]
    rec["scene"] = [{"class": o["class_name"], "pose": [round(v, 1) for v in pose_of(o)],
                     "measured_mm": [round(v * 1000, 1) for v in o["measured_m"]]} for o in objects]   # 면 · 높이는 잰 크기로 안다
    bad = scene_problems(objects, combo)
    if args.eval and not bad and not orders.sim:               # 시뮬은 씨앗이 같으면 장면이 같다
        f = RUNS / "eval_scene.json"
        if not f.is_file():
            f.write_text(json.dumps(objects, ensure_ascii=False))
        bad = scene_shift(json.loads(f.read_text()), objects)
    missing = [b for b in bad if b.startswith("물건이 조합과 다름")]
    if missing and objects:
        # 2026-12-03: 조합과 비교해 멈추지 않는다. YOLO 로 보인 물건 그대로 주문 (학습 · 평가 모두). 못 본 물건은 기록만, 벌점 없음
        rec["undetected"] = missing[0]
        print(f"  YOLO 로 보인 물건으로 진행 (참고: {missing[0].replace('물건이 조합과 다름: ', '')})")
        bad = [b for b in bad if b not in missing]
        seen = {}
        for o in objects:
            n = NAME.get(o["class_name"], o["class_name"])
            seen[n] = seen.get(n, 0) + 1
        gone = [PID[n] for n, c in (combo or {}).items() if seen.get(n, 0) < c and n in PID]
        if orders.sim and gone:
            # 시뮬: 못 본 물건을 작업대에서 치워 장면을 주문과 같게 (YOLO 가 장마다 보였다 안 보였다 해 인식 실패 · 상자 바뀜이 났음)
            print(f"  시뮬: YOLO 가 못 본 물건 치움 {gone}")
            orders.remove_items(gone)
            rec["removed"] = gone
    if bad:
        rec["end"] = "SCENE_NOT_READY"
        print("  주문하지 않습니다 (에포크로 세지 않음):\n   - " + "\n   - ".join(bad))
        return rec
    rec["photo"] = newest_photo(wall)                         # 어느 면이 위인지는 이 사진으로 확인
    print("  거리 · 조합 확인됨.")
    if input("  작업대에서 손을 빼고 Enter = 주문, 다시 놓으려면 r: ").strip():
        rec["end"] = "SCENE_NOT_READY"
        return rec
    if orders.sim:
        rec["truth_start"] = orders.truth()                   # 주문 직전 물건 자리 (실패 종류를 정답으로 가리려고)
        if orders.state.get("settings"):                      # 시뮬 서버가 실제로 쓰는 설정으로 기록 (루프 쪽 값보다 우선)
            rec["settings"] = {**(rec.get("settings") or {}), **orders.state["settings"]}
    step("2. 정책이 자리 선택 → 팝업 [네] (상자 안내 뒤 8초부터) → 로봇 제어 → CV 확인")
    rec["end"] = orders.speak(args.wait) if args.voice else orders.send(args.wait)
    rec["order_id"] = orders.order_id
    rec["loaded"] = orders.codes.count("ITEM_LOADED")
    rec["folder"] = str(RUNS / "epochs" / (orders.order_id or time.strftime("%H%M%S")))
    Path(rec["folder"]).mkdir(parents=True, exist_ok=True)
    if orders.plan:
        try:
            epoch_view.save_plan(rec["folder"], orders.plan)
        except Exception as e:
            print(f"  계획 그림 저장 실패: {e}")
        rec["grasp"] = [{"id": i["id"], **i["pick"]} for i in orders.plan["items"]]
        rec["lying"] = [i["product_id"] for i in orders.plan["items"] if i.get("tipped")]   # 눕혀 담는 계획인 물건
        rec["method"] = orders.plan["method"]
    rec["grip_log"] = orders.grips
    if orders.sim:
        rec["truth"] = orders.truth()
        rec["tipped"] = [t["product_id"] for t in rec["truth"]                 # 작업대에 남아 기울거나 누운 물건 (성공한 에포크도, 기록만)
                         if not t.get("in_box") and (t.get("tilt_deg", 0) > TIP_DEG or t.get("up_axis", "z") != "z")]
        inside = sum(i["in_box"] for i in rec["truth"])
        rec["cv_matches_truth"] = inside == rec["loaded"]
        print(f"  시뮬 정답: 상자 안 {inside}개 / CV 판정 {rec['loaded']}개" + ("" if rec["cv_matches_truth"] else "  ※ 다름"))
    step("3. 로봇 결과 기록")
    rec["learn"] = learn(args, before, rec, orders, counts)
    print("  " + rec["learn"])
    if rec["end"] != "ORDER_DONE" and (orders.sim or rec["end"] not in STOP_END | {"USER_CANCELLED", "NO_PLANNER", "TIMEOUT"}):   # 시뮬은 실패하면 늘 home
        rec["home"] = orders.go_home()
        print(f"  로봇 home: {rec['home']}")
    rec["seconds"] = round(time.monotonic() - t0, 1)
    return rec


def eval_summary():
    f = RUNS / "eval_log.jsonl"
    rows = [json.loads(x) for x in f.read_text().splitlines() if x.strip()] if f.is_file() else []
    print("\n##### 최선 배치 비교 (같은 물건 자리 · 같은 면)")
    for label in dict.fromkeys(r["eval"] for r in rows):
        g = [r for r in rows if r["eval"] == label and "reward" in r]
        if g:
            ok = [r for r in g if r.get("all_loaded")]
            print(f"  {label:10} {len(g)}회  성공 {len(ok)}  평균 점수 {sum(r['reward'] for r in g) / len(g):+.2f}  모델 {sorted({r['model'] for r in g})}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--python", required=True)
    ap.add_argument("--checkpoint", type=Path, required=True)
    ap.add_argument("--epochs", type=int, default=10, help="갱신 간격. 평가(--eval)에서 0 이면 평가 조합 수")
    ap.add_argument("--settings", default="", help="이번 실행 설정 기록 (예: cv=truth,faults=off,assist=off). 설정이 다른 평가는 비교하지 않음")
    ap.add_argument("--voice", action="store_true", help="마이크로 주문")
    ap.add_argument("--wait", type=float, default=1800.0)
    ap.add_argument("--combos", default="", help="학습 조합을 직접 (돌아가며). 비우면 자동: 에포크마다 다른 조합")
    ap.add_argument("--products", default=PRODUCTS, help="자동 조합에 쓸 상품 (all = 7종)")
    ap.add_argument("--min-items", type=int, default=2, help="한 주문의 최소 물건 수 (1개짜리 조합 없음)")
    ap.add_argument("--max-items", type=int, default=5)
    ap.add_argument("--max-each", type=int, default=1, help="같은 상품 최대 개수 (기본 1: 각 상품 1개씩만 있음)")
    ap.add_argument("--no-partial", action="store_true", help="상자에 다 안 들어가는 조합은 뺌 (기본: 일부만 담고 못 담은 물건 벌점)")
    ap.add_argument("--combo-seed", type=int, default=1)
    ap.add_argument("--no-db", action="store_true", help="MongoDB 에 저장하지 않음")
    ap.add_argument("--eval", default="", help="배우지 않고 최선 배치만 비교 (이름: before · after)")
    ap.add_argument("--sim", action="store_true", help="MuJoCo 자동 실행 (물건 놓기 · [네] · 질문을 자동으로)")
    ap.add_argument("--batches", type=int, default=1, help="10 에포크 배치를 이어서 몇 번 (시뮬)")
    ap.add_argument("--sim-seed", type=int, default=100)
    ap.add_argument("--stuck-auto", action="store_true", help="놓는 동안 힘 센서로 걸린 시간을 잼 (기본은 사람이 입력)")
    ap.add_argument("--cv-apply", action="store_true", help="상자 사진 점수(J5 · 계획과의 차이)를 반영. 기본은 기록만")
    args = ap.parse_args()
    if not args.checkpoint.is_file():
        sys.exit(f"시작 모델 없음: {args.checkpoint}")
    RUNS.mkdir(parents=True, exist_ok=True)
    if not args.eval:
        backup = args.checkpoint.with_name(time.strftime("ppo_before_%m%d_%H%M%S.pt"))
        shutil.copy2(args.checkpoint, backup)
        print(f"시작 모델 보관: {backup} ({sha(backup)})")
    print(f"물건은 로봇에서 {REACH_MM[0] + 10:.0f} ~ {REACH_MM[1] - 10:.0f} mm 안에 놓습니다 (UI 카메라 화면의 자주색 선 사이).")
    combos = choose_combos(args)
    args.source = "mujoco" if getattr(args, "sim", False) else "real"
    args.db = None if args.no_db else rl_db.connect()
    done_, left_ = rl_db.sync(args.db) if args.db is not None else (0, 0)
    if args.db is not None:
        print(f"DB 연결됨 (RLEpisode · RLUpdate, 구분 {args.source})" + (f", 남겨 둔 기록 {done_}개 올림" if done_ else ""))
    args.code, args.tries, args.skips, missed, batches = code_id(), 0, 0, 0, 0
    if args.sim:
        import builtins
        builtins.input = sim_input
    orders, counts, log = Orders(args.stuck_auto), {"unseen": 0, "stop": 0}, RUNS / "eval_log.jsonl" if args.eval else LOG
    done = 0
    args.settings_d = dict(kv.split("=", 1) for kv in args.settings.split(",") if "=" in kv)
    if args.eval and args.epochs <= 0:                # 평가 기본: 평가 조합마다 한 번씩
        args.epochs = len(combos)
    eval_sim = bool(args.eval and args.sim)           # 시뮬 평가: 시도한 횟수로 셈 (조합마다 정확히 한 번, 안 셈도 그 조합의 결과)
    args.eval_retried = False
    if args.sim:
        orders.start_sim()
    while True:
        past = history()
        loop, n = len(past) // args.epochs + 1, done if args.eval else len(pending())
        if n and not args.eval:
            summary(past[-n:], f"배치 {loop} 이어서 (남은 {args.epochs - n})")
        while (n < args.epochs) if args.eval else not ready_to_update(n, args.epochs):
            args.combo_index = (done if eval_sim else ((done if args.eval else len(history())) + args.skips)) % len(combos)
            combo = combos[args.combo_index]
            print(f"\n================ {'평가 ' + args.eval if args.eval else f'배치 {loop}'} · 에포크 {n + 1}/{args.epochs} ================")
            print(f"이번 조합: {combo_text(combo)}" + ("  (처음 놓은 자리 · 각도 · 윗면을 그대로)" if args.eval else ""))
            a = input("상자를 비우고 물건을 놓은 뒤 손을 빼고 Enter (로봇이 관찰 자세로 움직여 거리를 확인, 끝내기 q): ").strip().lower()
            if a:                                         # 빈 Enter 만 시작. 다른 글자로는 로봇이 움직이지 않는다
                if a == "q":
                    summary(history()[-n:] if n and not args.eval else [], f"배치 {loop} 중간")
                    return 0
                print("시작하지 않음 (Enter 만 누르면 시작, q 는 끝내기)")
                continue
            if args.sim:                                  # 강제 종료 횟수는 한 에포크 안에서만 (시뮬은 에포크마다 장면을 새로 놓음, 2026-12-02)
                counts.update(stop=0, unseen=0)
            rec = epoch(args, orders, n + 1, combo, counts)
            rec["loop"] = loop
            if rec.get("episode"):
                saved = rl_db.save_episode(args.db, rec, rec["episode"], args.source)
                print("  DB(RLEpisode)에 저장" if saved else "  이 컴퓨터에 남김 (나중에 rl_db.py sync)")
            with log.open("a") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            print(f"[에포크 {n + 1}] {rec['end']} · 담김 {rec['loaded']}개")
            if rec["end"] in ("NO_PLANNER", "NO_VOICE_NODE", "TIMEOUT"):
                print("계획 · 음성 노드가 꺼졌거나 응답이 없어 멈춥니다. 터미널 1 과 로봇을 확인하세요.")
                return 1
            if eval_sim:
                if "reward" not in rec and not args.eval_retried:    # 점수가 안 나온 시도(장면 준비 실패 등): 같은 조합 · 같은 장면으로 한 번 더
                    args.eval_retried = True
                    print("  평가: 점수가 안 나와 같은 장면으로 한 번 더 시도합니다")
                else:
                    args.eval_retried = False
                    done += 1
                n = done
            elif args.eval:
                done += int("reward" in rec and rec.get("greedy", False))
                n = done
            else:
                n = len(pending())                        # 기록된 것만 에포크로 센다 (검출 실패 · 취소는 다시)
            if args.sim:                                  # 세지 못한 시도가 이어지면 다음 조합으로, 계속 안 되면 끝
                missed = 0 if rec.get("learned") or (args.eval and "reward" in rec) else missed + 1
                args.skips += missed > 0 and not eval_sim
                if missed >= 12:
                    print("12번 이어서 에포크로 세지 못해 멈춥니다. 터미널 1 로그를 확인하세요.")
                    return 1
            if args.sim:
                prune(CAMERA_DIR, "*.jpg", 200)
                prune(RUNS / "epochs", "*/*.png", 600)
                if counts["stop"] >= MAX_STOPS or counts["unseen"] >= MAX_UNSEEN:      # 벌점(-10)은 이미 기록됨. 시뮬은 다음 에포크로
                    print(f"  강제 종료 기준 도달 (멈춤 {counts['stop']} · 인식 실패 {counts['unseen']}) → 벌점 기록, 세기 초기화")
                    counts.update(stop=0, unseen=0)
            if counts["stop"] >= MAX_STOPS or counts["unseen"] >= MAX_UNSEEN:
                print(f"강제 종료: 작업 멈춤 {counts['stop']}회 · 인식 실패 {counts['unseen']}회. 로봇 · 카메라를 확인한 뒤 다시 켜세요.")
                summary(history()[-n:] if n and not args.eval else [], f"배치 {loop} 중간")
                return 1
            if rec["end"] not in OK_END | {"DETECT_FAILED", "SCENE_NOT_READY", "VERIFY_RETRY_EXCEEDED"}:
                if input("실패했습니다. 그리퍼 · 상자 · 작업대를 확인했으면 yes (그 밖은 끝): ").strip() != "yes":
                    summary(history()[-n:] if n and not args.eval else [], f"배치 {loop} 중간")
                    return 1
        if args.eval:
            eval_summary()
            return 0
        if not batch_update(args):
            return 1
        summary(history()[-args.epochs:], f"배치 {loop} 끝")
        batches += 1
        if args.sim and batches < args.batches:
            print(f"배치 {batches}/{args.batches} 끝 → 이어서 다음 {args.epochs} 에포크")
            continue
        if input(f"다음 {args.epochs} 에포크를 이어서 하려면 Enter, 끝내려면 q: ").strip().lower() == "q":
            return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\n루프만 멈췄습니다. 이미 시작한 로봇 동작은 계속될 수 있으니 터미널 1 이나 비상정지로 멈추세요.")
