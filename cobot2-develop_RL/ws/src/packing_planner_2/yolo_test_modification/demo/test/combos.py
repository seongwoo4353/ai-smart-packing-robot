#!/usr/bin/env python3
"""강화학습 주문 조합: 에포크마다 다른 조합, 평가용은 따로 (2026-12-01). 로봇 · ROS 없이 동작 (강화학습 파이썬으로 실행).

  combos.py --products all --min-items 2 --max-items 5 --max-each 1 --seed 1      (all = Phase 2 상품 7종, 기본)
같은 상품은 기본 1개만 (2026-12-02: DB 상품 7종이 각 1개씩만 있음 → 서로 다른 상품 2 ~ 5개).
담을 수 있는 조합만 남긴다 (실제 설정 · 도달 거리 · 팔 높이 한도로 풀어 봄). 같은 설정이면 늘 같은 순서다.
어느 상자에도 다 안 들어가는 조합은 "일부 적재" 로 남긴다 (--no-partial 이면 뺌): 계획이 가장 많이 담고, 못 담은 물건마다 벌점 (2026-12-02).
시뮬 작업대에 다 보이게 놓을 수 없는 조합은 뺀다 (씨앗 3개 모두 놓여야 함, 2026-12-02: 5개짜리에서 SCENE_NOT_READY 방지).
결과는 demo/runs/combos_cache/ 에 저장해 두고, 상품 · 개수 · 설정 파일이 같으면 다시 풀지 않는다 (2026-12-02).
"""
import hashlib
import argparse
import itertools
import json
import os
import random
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "ws/src" / p) for p in ("packing_planner", "robot_control", "mujoco_sim")]

PID = {"빼빼로": "P001", "오레오": "P002", "마이쮸": "P003", "다이제": "P004", "초코송이": "P005", "초코비": "P006", "초코픽": "P007"}
LIMIT = {"마이쮸": 3}                 # --max-each 를 2 이상으로 줄 때 상품별 최대 (그 밖은 2)
EVAL_SHARE = 5                        # 여러 개짜리 조합 5개 중 1개는 평가용


def all_combos(products, max_items, min_items=1, max_each=None):
    """max_each: 같은 상품 최대 개수 (None = LIMIT 규칙: 마이쮸 3 · 그 밖 2)."""
    out = []
    for n in range(min_items, max_items + 1):
        for c in itertools.combinations_with_replacement(products, n):
            d = {k: c.count(k) for k in dict.fromkeys(c)}
            if all(v <= (LIMIT.get(k, 2) if max_each is None else min(max_each, LIMIT.get(k, 2))) for k, v in d.items()):
                out.append(d)
    return out


def arrange(combos, seed):
    """섞되, 바로 앞과 물건이 가장 덜 겹치는 조합을 다음에 놓는다 (비슷한 조합이 이어지지 않게)."""
    rng, left, out = random.Random(seed), list(combos), []
    rng.shuffle(left)
    while left:
        last = out[-1] if out else {}
        left.sort(key=lambda c: sum(min(v, last.get(k, 0)) for k, v in c.items()) / sum(c.values()))   # 같으면 섞은 순서
        out.append(left.pop(0))
    return out


def split(combos, seed):
    """(학습, 평가). 평가 조합은 학습에 나오지 않는다. 한 개짜리가 있으면 모두 학습에 둔다."""
    order = sorted(combos, key=lambda c: json.dumps(c, ensure_ascii=False, sort_keys=True))
    many = [c for c in order if sum(c.values()) > 1]
    random.Random(seed).shuffle(many)
    held = many[:len(many) // EVAL_SHARE]
    return arrange([c for c in order if c not in held], seed), arrange(held, seed)


def packable(combos, partial=False):
    """계획이 실제 설정으로 다 담을 수 있는 조합만 (여러 프로세스로 나눠 풂). partial: (다 담음, 상자에 다 안 들어감) 둘 다 돌려줌."""
    n = max(1, min(8, (os.cpu_count() or 2) - 1))
    with ProcessPoolExecutor(n) as ex:
        st = list(ex.map(_status_one, combos, chunksize=4))
    ok = [c for c, s in zip(combos, st) if s == "ok"]
    return (ok, [c for c, s in zip(combos, st) if s == "partial"]) if partial else ok


_SETUP = None


def _status_one(c):
    """"ok" = 다 담음, "partial" = 작업대에는 놓이지만 어느 상자에도 다 안 들어감, "" = 작업대에도 못 놓음."""
    global _SETUP
    if _SETUP is None:
        _SETUP = _load()
    products, s, tall_ok, tab = _SETUP
    if not on_table(c, tab):
        return ""
    return "ok" if _fits(c, products, s, tall_ok) else "partial"


def _load():
    from packing_planner.ontology import load_product_seed
    from packing_planner.phase2_setup import config_file, real_setup
    try:
        from packing_planner.phase2_plan import tall_ok       # 키 큰 물건의 팔 높이 한도 (시뮬 폴더)
    except ImportError:
        tall_ok = None
    folder = Path(config_file()).parent
    products = load_product_seed(str(folder / "mongo_seed.json"), str(folder / "ontology_seed.json"))
    return products, real_setup(), tall_ok, table()


TABLE_SEEDS = (1, 2, 3)


def table():
    """시뮬 작업대 배치에 쓸 값: 물건 크기 · 관찰 자세 · 손목 카메라. 없으면 None (거르지 않음)."""
    try:
        from mujoco_sim.layout import random_poses
        from robot_control.config import load_config
    except ImportError:
        return None
    from packing_planner.phase2_setup import config_file
    root = Path(__file__).resolve().parents[2]
    cfg = load_config(str(root / "ws/src/mujoco_sim/config/robot_sim.yaml"))
    seed = json.loads((Path(config_file()).parent / "mongo_seed.json").read_text(encoding="utf-8"))
    dims = {p["product_id"]: p for p in seed["products"]}
    return random_poses, dims, cfg["camera_scan"]["observe_posx"], cfg["vision"]["T_gripper2camera"]


def on_table(c, tab):
    if tab is None:
        return True
    place, dims, observe, hand_eye = tab
    items = {PID[k]: n for k, n in c.items()}
    try:
        for s in TABLE_SEEDS:
            place(dims, items, s, observe, hand_eye)
    except ValueError:
        return False
    return True


def _fits(c, products, s, tall_ok, tab=None):
    if not on_table(c, tab):
        return False
    from packing_planner.bin_packing import Item
    from packing_planner.phase2_baseline import reference_plan
    items = []
    for name, n in c.items():
        p = products[PID[name]]
        shape = p.shape if p.shape in ("box", "cylinder", "hex_prism") else "cylinder"
        items += [Item(f"{p.product_id}-{k}", p.product_id, tuple(float(v) for v in (p.length_mm, p.width_mm, p.height_mm)),
                       weight_g=float(p.weight_g or 0), shape=shape) for k in range(n)]
    for box in s.boxes:
        base, pose = s.accept(box), s.poses.get(box.box_id, s.default_pose)

        def accept(p, index, base=base, box=box, pose=pose):
            return base(p, index) and (tall_ok is None or tall_ok(p, box, pose, None))
        if reference_plan(items, box, s.grip, s.config, accept, seconds=1.0):
            return True
    return False


def cache_file(names, lo, hi, each=None):
    from packing_planner.phase2_setup import config_file
    folder = Path(config_file()).parent
    h = hashlib.sha256(json.dumps([names, lo, hi] + ([] if each is None else [each]), ensure_ascii=False).encode())
    root = Path(__file__).resolve().parents[2] / "ws/src/mujoco_sim"
    extra = [p for p in (root / "mujoco_sim/layout.py", root / "config/robot_sim.yaml") if p.is_file()]
    for f in sorted(folder.glob("*.json")) + sorted(folder.glob("*.yaml")) + [Path(__file__)] + extra:
        h.update(f.read_bytes())
    return Path(__file__).resolve().parents[1] / "runs/combos_cache" / f"{h.hexdigest()[:16]}.json"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--products", default="all")
    ap.add_argument("--min-items", type=int, default=2)
    ap.add_argument("--max-items", type=int, default=5)
    ap.add_argument("--max-each", type=int, default=1, help="같은 상품 최대 개수 (기본 1 = 각 상품 1개씩)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-partial", action="store_true", help="상자에 다 안 들어가는 조합은 뺌 (기본은 일부 적재로 넣음)")
    a = ap.parse_args()
    names = list(PID) if a.products == "all" else [x.strip() for x in a.products.split(",") if x.strip()]
    bad = [n for n in names if n not in PID]
    if bad:
        sys.exit(f"모르는 상품 {bad}. 가능: {', '.join(PID)}")
    every = all_combos(names, a.max_items, a.min_items, a.max_each)
    f = cache_file(names, a.min_items, a.max_items, a.max_each)
    if f.is_file():
        saved = json.loads(f.read_text())
        good, part = ([c for c in saved.get(k, []) if c in every] for k in ("ok", "partial"))
    else:
        print(f"조합 {len(every)}가지를 담을 수 있는지 풀어 봅니다 (처음 한 번, 몇 분)", file=sys.stderr, flush=True)
        good, part = packable(every, partial=True)
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps({"ok": good, "partial": part}, ensure_ascii=False))
    use = good if a.no_partial else good + part
    train, held = split(use, a.seed)
    print(json.dumps({"train": train, "eval": held, "partial": [] if a.no_partial else part,
                      "dropped": [c for c in every if c not in use]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
