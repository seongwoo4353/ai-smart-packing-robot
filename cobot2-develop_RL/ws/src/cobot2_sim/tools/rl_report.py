"""rl_results.sqlite 요약: 학습 목록, 평가 곡선, 물건 · 자세별 성공률 (규칙 기준선과 비교).

실행:
  ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/rl_report.py            # 학습 목록
  ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/rl_report.py <run_id>   # 그 학습의 평가 곡선 + 물건별 표
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cobot2_sim.rl_store import RunStore  # noqa: E402  (robot_control 없이 쓰도록 이 모듈만 불러옴)


def main() -> None:
    store = RunStore()
    try:
        if len(sys.argv) > 1:
            show_run(store, sys.argv[1])
        else:
            list_runs(store)
    finally:
        store.close()


def list_runs(store: RunStore) -> None:
    rows = store.query("SELECT r.run_id, r.kind, r.started, r.finished, r.note,"
                       " (SELECT COUNT(*) FROM episodes e WHERE e.run_id = r.run_id) FROM runs r ORDER BY started")
    for run_id, kind, started, finished, note, episodes in rows:
        print(f"{run_id:<32} {kind:<6} {started} ~ {finished or '진행 중':<19} 에피소드 {episodes:>6}  {note}")


def show_run(store: RunStore, run_id: str) -> None:
    curve = store.query("SELECT timesteps, SUM(successes), SUM(episodes) FROM evals WHERE run_id = ?"
                        " GROUP BY timesteps ORDER BY timesteps", (run_id,))
    print("결정 수   성공률")
    for steps, ok, total in curve:
        print(f"{steps:>8}   {ok / total:.0%} ({ok}/{total})")
    if not curve:
        return
    last = curve[-1][0]
    rule = store.query("SELECT run_id FROM runs WHERE kind = 'rule' ORDER BY started DESC LIMIT 1")
    rule_rates = item_rates(store, rule[0][0], 0) if rule else {}
    print(f"\n물건 · 자세별 (결정 {last}) vs 규칙 {rule[0][0] if rule else '없음'}")
    for key, (ok, total) in item_rates(store, run_id, last).items():
        base = rule_rates.get(key)
        base_text = f"{base[0]}/{base[1]}" if base else "-"
        print(f"  {key[0]} {key[1]:<9} RL {ok}/{total}   규칙 {base_text}")


def item_rates(store: RunStore, run_id: str, timesteps: int) -> dict[tuple[str, str], tuple[int, int]]:
    rows = store.query("SELECT product_id, pose, successes, episodes FROM evals WHERE run_id = ? AND timesteps = ?",
                       (run_id, timesteps))
    return {(pid, pose): (ok, total) for pid, pose, ok, total in rows}


if __name__ == "__main__":
    main()
