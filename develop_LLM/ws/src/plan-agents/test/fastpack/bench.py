"""④ 비교: plan-agents eval 장면마다 fastpack 결정 · 계산 시간 vs 지금 baseline (설계 9).

  python3 -m fastpack.bench                         # 전체 장면 (test/ 폴더에서)
  python3 -m fastpack.bench s1_four s12_hex --time 5
  python3 -m fastpack.bench --serial                # 상자 병렬 끔 (효과 비교용)

정답 비교 기준: runs/eval_*/summary.md 의 baseline (그리퍼 여유 포함 · 규칙 포함) 상자.
fastpack 은 그리퍼 여유를 보지 않으므로 '더 작은 상자' 가 나오면 그 효과다 (틀린 것이 아니라 제약이 다름).
결과: runs/fastpack_<시각>/summary.md · rows.jsonl
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
os.chdir(ROOT)

from agent.data_store import load_config  # noqa: E402

import run  # noqa: E402

from .cache import FileCache  # noqa: E402
from .common import BoxSpec  # noqa: E402
from .solve import solve  # noqa: E402


def baseline_rows() -> dict:
    """장면 → (baseline 상자, 계산 초, gt, gt_no_rules). 최신 eval 값이 앞 값을 덮음."""
    out = {}
    for f in sorted(glob.glob(str(ROOT / "runs" / "eval_*" / "summary.md"))):
        L = open(f, encoding="utf-8").read().splitlines()
        if not L:
            continue
        h = [c.strip() for c in L[0].split("|")[1:-1]]
        for line in L[2:]:
            c = [x.strip() for x in line.split("|")[1:-1]]
            if len(c) != len(h):
                continue
            r = dict(zip(h, c))
            if r.get("mode") == "baseline" and r.get("faults") == "-" and r.get("gt_no_rules"):
                out[r["scene"]] = {"boxes": r.get("boxes") or r.get("box"), "sec": float(r["sec"]),
                                   "gt": r["gt"], "gt_no_rules": r["gt_no_rules"]}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenes", nargs="*")
    ap.add_argument("--time", type=float, default=5.0, help="상자 하나 탐색 시간 상한 (초)")
    ap.add_argument("--nodes", type=int, default=20000)
    ap.add_argument("--serial", action="store_true")
    ap.add_argument("--cache", default="", help="저장된 답 파일 (비우면 안 씀)")
    ap.add_argument("--out", default="")
    a = ap.parse_args()

    cfg = load_config(None)
    names = a.scenes or sorted((Path(p).stem for p in glob.glob("data/scenes/s*.json")),
                               key=lambda s: int(s.split("_")[0][1:]))
    base = baseline_rows()
    out_dir = Path(a.out) if a.out else ROOT / "runs" / f"fastpack_{time.strftime('%Y%m%d_%H%M%S')}"
    out_dir.mkdir(parents=True, exist_ok=True)
    cache = FileCache(a.cache) if a.cache else None
    rows = []
    for name in names:
        s = run.make_session(cfg, f"data/scenes/{name}.json", None, False, out_dir / "_sess" / name)
        s.observe_table()
        boxes = [BoxSpec(b.box_id, tuple(float(v) for v in b.inner)) for b in s.store.boxes]
        r = solve(s.items, boxes, cfg, time_s=a.time, max_nodes=a.nodes, parallel=not a.serial, cache=cache)
        b = base.get(name, {})
        fp = "+".join(r["box_ids"]) if r["complete"] else ("+".join(r["box_ids"]) + "(덜 넣음)")
        bl = b.get("boxes", "")
        vol = {x.box_id: x.volume for x in boxes}
        def total(ids):  # noqa: E306
            return sum(vol.get(i, 0) for i in ids.replace("(덜 넣음)", "").split("+") if i)
        if not bl:
            cmp_ = "-"
        elif fp == bl:
            cmp_ = "같음"
        elif total(fp) < total(bl):
            cmp_ = "더 작음"
        else:
            cmp_ = "더 큼"
        row = {"scene": name, "n": len(s.items), "fastpack": fp, "baseline": bl, "cmp": cmp_,
               "fp_sec": round(r["seconds"], 2), "bl_sec": b.get("sec"), "unknown": r["unknown"],
               "verify_ok": all(not x["verify"] for x in r["boxes"]), "cache_hit": r["cache_hit"],
               "per_box": r["per_box"]}
        rows.append(row)
        print(json.dumps({k: row[k] for k in ("scene", "n", "fastpack", "baseline", "cmp", "fp_sec", "bl_sec",
                                              "unknown", "verify_ok")}, ensure_ascii=False), flush=True)
    with open(out_dir / "rows.jsonl", "w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
    lines = ["| scene | n | fastpack | baseline | 비교 | fastpack 초 | baseline 초 | 모름 | 검사 |",
             "|---|---|---|---|---|---|---|---|---|"]
    for row in rows:
        lines.append(f"| {row['scene']} | {row['n']} | {row['fastpack']} | {row['baseline']} | {row['cmp']} | "
                     f"{row['fp_sec']} | {row['bl_sec']} | {','.join(row['unknown']) or '-'} | "
                     f"{'통과' if row['verify_ok'] else '실패'} |")
    fs = [r["fp_sec"] for r in rows]
    bs = [r["bl_sec"] for r in rows if r["bl_sec"] is not None]
    lines += ["", f"fastpack 합 {sum(fs):.1f} s · 최대 {max(fs):.1f} s | baseline 합 {sum(bs):.1f} s · 최대 {max(bs, default=0):.1f} s",
              f"결정: 같음 {sum(r['cmp']=='같음' for r in rows)} · 더 작음 {sum(r['cmp']=='더 작음' for r in rows)} · "
              f"더 큼 {sum(r['cmp']=='더 큼' for r in rows)} · 모름 있는 장면 {sum(bool(r['unknown']) for r in rows)} · "
              f"검사 실패 {sum(not r['verify_ok'] for r in rows)}"]
    (out_dir / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines[-2:]))
    print(f"기록: {out_dir}")


if __name__ == "__main__":
    main()
