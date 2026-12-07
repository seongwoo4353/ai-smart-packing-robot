"""평가: 장면 × 고장 경우를 baseline(규칙) 과 LLM 에이전트로 돌려 비교한다.

지표
  - 최소 상자 정답률: 고른 상자 == ground_truth_min_box (작은 상자부터 9가지 정렬 + 모든 투입 순서까지 탐색)
  - 완료율: final_check 통과 (정답이 '안 들어감'이면 abort 한 것이 정답)
  - 폐루프: 고장을 확인(verify)으로 잡았는지, 확인 없이 넘어간 단계 수(하네스가 막으므로 0이어야 함)
  - 비용: tool 호출 수, 시간, 토큰

예) python3 eval.py               # baseline 만
    python3 eval.py --llm         # baseline + LLM (OpenAI 요금 발생)
    python3 eval.py --llm --resume runs/eval_20261129_102415   # 중간에 끊긴 평가 이어서 (끝난 경우는 건너뜀)

중간에 끊겨도 결과가 남도록 경우 하나가 끝날 때마다 summary.md 를 다시 쓴다.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from agent.baseline import run_baseline                      # noqa: E402
from agent.data_store import ensure_openai_key, load_config  # noqa: E402
from run import DEFAULT_REQUEST, make_session                # noqa: E402

CASES = [
    ("s1_four", []), ("s2_pepero_jelly", []), ("s3_oreo_jelly2", []), ("s4_pepero2_jelly2", []), ("s5_too_many", []),
    ("s1_four", ["1:drop"]), ("s1_four", ["1:rotate"]), ("s1_four", ["1:offset:0:14:always"]),
    ("s3_oreo_jelly2", ["2:offset:20:0"]), ("s1_four", ["1:offset:0:30:always"]),
    # 포장 조건 (같은 온도끼리 · 차가운 것 아래 · 무거운 것 아래 · 귀중품 위로)
    ("s6_cold_mix", []), ("s7_valuable", []), ("s8_two_valuables", []), ("s9_cold_vs_heavy", []), ("s10_all_rules", []),
    ("s6_cold_mix", ["1:offset:0:15:always"]), ("s10_all_rules", ["2:drop"]),
    # 형태 (원통 · 육각기둥)
    ("s11_cylinders", []), ("s12_hex", []), ("s13_mixed_shapes", []), ("s11_cylinders", ["1:rotate"]),
    # 같은 크기 · 온도 · 무게만 다른 블록 (같은 속성끼리)
    ("s14_blocks_temp", []), ("s15_blocks_weight", []), ("s16_blocks_four", []), ("s17_blocks_eight", []),
    ("s18_blocks_hot", []), ("s19_blocks_conflict", []),
    # 빈틈없이 채우기
    ("s20_fill_exact", []), ("s21_fill_overflow", []), ("s22_fill_layers", []), ("s23_fill_conflict", []),
    ("s24_fill_std_blocks", []), ("s22_fill_layers", ["3:offset:0:12:always"]),
    # 가장 큰 상자에도 다 안 들어감 → 최대한 넣고 상태를 새로 정의해 다시 판단 (s5 = 경우 4)
    ("s25_overflow_blocks", []), ("s26_overflow_mixed", []), ("s5_too_many", ["2:offset:12:0:always"]),
]


def judge(s, gt) -> dict:
    ev = s.events
    faults_seen = sum(e["kind"] == "verify" and e["status"] != "ok" for e in ev)
    aborted = any(e["kind"] == "abort" for e in ev)
    return {
        "box": s.box_id, "gt": gt,
        # 정답 상자가 없으면(어느 상자에도 다 안 들어감) → 여러 상자로 끝까지 넣으면 정답
        "box_ok": (s.box_id == gt and not s.rounds) if gt else (s.finished and bool(s.rounds)),
        "boxes": "+".join(str(r["box_id"]) for r in s.rounds + [{"box_id": s.box_id}]),
        "finished": s.finished, "aborted": aborted,
        "verify_problems": faults_seen,
        "retries": sum(e["kind"] == "retry" for e in ev),
        "replans": sum(e["kind"] == "replan" for e in ev),
        "try_packs": sum(e["kind"] == "try_pack" for e in ev),
        "rule_viol_actual": len(s.engine.violations(s._done_actuals())),
        "unverified_exec": sum(1 for k, e in enumerate(ev) if e["kind"] == "execute"
                               and any(x["kind"] == "execute" for x in ev[k + 1:k + 2])),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--llm", action="store_true")
    ap.add_argument("--only", type=int, nargs="*", help="CASES 번호만")
    ap.add_argument("--resume", default=None, help="끊긴 eval 폴더: report.json 이 있는 경우는 다시 돌리지 않음")
    a = ap.parse_args()
    cfg = load_config()
    if a.resume:
        out_dir = Path(a.resume).resolve()
        if not out_dir.is_dir():
            sys.exit(f"--resume 폴더 없음: {out_dir}")
    else:
        out_dir = ROOT / "runs" / f"eval_{time.strftime('%Y%m%d_%H%M%S')}"
    rows = []
    modes = ["baseline"] + (["llm"] if a.llm else [])
    if a.llm and not ensure_openai_key(cfg):
        sys.exit("OPENAI_API_KEY 없음")
    total = sum(1 for ci in range(len(CASES)) if not a.only or ci in a.only) * len(modes)
    for ci, (scene, faults) in enumerate(CASES):
        if a.only and ci not in a.only:
            continue
        for mode in modes:
            rd = out_dir / f"{ci:02d}_{scene}_{mode}"
            done = _load_done(rd / "report.json")
            if done is not None:
                rows.append(done)
                print(f"건너뜀 (이미 끝남): {rd.name}")
                continue
            s = make_session(cfg, ROOT / "data" / "scenes" / f"{scene}.json", faults, False, rd)
            from agent.packing_engine import make_items
            its = make_items(s.detector.detect(None, "fixed"), s.store, s.engine.allow_tipping)
            gt = s.engine.ground_truth_min_box(its)
            rules = s.engine.rules
            s.engine.rules = {}
            gt0 = s.engine.ground_truth_min_box(its)
            s.engine.rules = rules
            t0 = time.time()
            extra = {}
            if mode == "baseline":
                run_baseline(s)
            else:
                from agent.llm_agent import run_llm_agent
                try:
                    extra = run_llm_agent(s, cfg, DEFAULT_REQUEST, verbose=False)
                except Exception as e:   # 한 경우 실패가 전체 평가를 멈추지 않게
                    extra = {"error": repr(e)}
            j = judge(s, gt)
            j.update(gt_no_rules=gt0, est_s=(s.motion or {}).get("est_seconds", ""), case=ci, scene=scene, faults=",".join(faults) or "-", mode=mode,
                     route_saving_s=(s.motion or {}).get("route_saving_s", ""),
                     sec=round(time.time() - t0, 1), tool_calls=extra.get("n_tool_calls", ""),
                     tokens=sum(extra.get("tokens", {}).values()) if extra.get("tokens") else "",
                     error=extra.get("error", ""), method=(extra.get("final_json") or {}).get("packing_method", ""))
            s.dump({"mode": mode, "faults": faults, "judge": j, "llm": extra})
            rows.append(j)
            print(json.dumps({k: j[k] for k in ("case", "scene", "faults", "mode", "boxes", "gt", "gt_no_rules", "box_ok",
                                                "finished", "rule_viol_actual",
                                                "verify_problems", "retries", "replans", "est_s", "tool_calls",
                                                "tokens", "sec", "error")}, ensure_ascii=False))
            write_summary(out_dir, rows, modes, total)   # 매 경우마다: 중간에 끊겨도 지금까지 결과가 남음

    md = write_summary(out_dir, rows, modes, total)
    print(md)
    print(f"\n저장: {out_dir / 'summary.md'}")


def _load_done(p: Path) -> dict | None:
    """이미 끝난 경우의 judge. 리포트가 없거나 깨졌으면(쓰다가 끊김) None → 다시 돌림."""
    try:
        return json.loads(p.read_text(encoding="utf-8"))["judge"]
    except (OSError, ValueError, KeyError, TypeError):
        return None


def write_summary(out_dir: Path, rows: list[dict], modes: list[str], total: int) -> str:
    hdr = ["case", "scene", "faults", "mode", "boxes", "gt", "gt_no_rules", "box_ok", "finished", "aborted",
           "rule_viol_actual", "verify_problems", "retries", "replans", "try_packs", "est_s", "route_saving_s", "tool_calls", "tokens", "sec"]
    md = ["| " + " | ".join(hdr) + " |", "|" + "---|" * len(hdr)]
    md += ["| " + " | ".join(str(r[h]) for h in hdr) + " |" for r in rows]
    for m in modes:
        rs = [r for r in rows if r["mode"] == m]
        md.append(f"\n**{m}**: 상자 정답 {sum(r['box_ok'] for r in rs)}/{len(rs)}, "
                  f"완료 {sum(r['finished'] for r in rs)}/{len(rs)}")
    methods = [f"- case {r['case']} ({r['scene']} {r['faults']}): {r['method']}" for r in rows if r.get("method")]
    if methods:
        md += ["\n### LLM 정리 방법 설명"] + methods
    md.append(f"\n_{len(rows)}/{total} 행 완료_")
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp = out_dir / "summary.md.tmp"
    tmp.write_text("\n".join(md), encoding="utf-8")
    tmp.replace(out_dir / "summary.md")       # 쓰는 중에 끊겨도 반쪽 파일이 남지 않게
    return "\n".join(md)


if __name__ == "__main__":
    main()
