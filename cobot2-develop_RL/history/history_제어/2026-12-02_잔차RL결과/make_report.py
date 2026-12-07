"""잔차 RL 1차 결과: 기록(~/cobot2_rl_runs)에서 수치 CSV 와 그래프 SVG 를 만든다 (표준 라이브러리만 씀).

실행 (이 폴더에서): python3 make_report.py
읽는 것: rl_results.sqlite (규칙 기준선 판별 기록), 각 run 의 eval_offsets.jsonl · episodes.jsonl
만드는 것: data/*.csv, charts/*.svg
"""

from __future__ import annotations

import collections
import csv
import json
import sqlite3
from pathlib import Path

RUNS = Path.home() / "cobot2_rl_runs"
OUT = Path(__file__).resolve().parent
FIRST_RUN = RUNS / "2026-12-02_1023_residual"    # 0 ~ 3,996 step (2,000 step 에서 최고 73 %)
RESUMED_RUN = RUNS / "2026-12-02_1308_residual"  # 3,996 step 모델에서 이어 학습, 8,000 step 에서 멈춤
RESUME_STEP = 3996
RULE_RUN = "2026-12-02_1016_rule_residual"                 # 공통 기준선 61 %
RULE_V1_RUN = "2026-12-02_1207_rule_residual_residual_v1"  # 규칙 + 잔차 RL 보정 (누운 둥근 물건 10 mm 더 깊게)

ITEM_NAMES = {"P002": "오레오", "P004": "다이제", "P007": "초코픽"}
POSE_NAMES = {"end": "세로", "flat": "평평", "lying": "누움", "standing": "세움"}
CATEGORIES = [("P002", "end"), ("P002", "flat"), ("P004", "lying"), ("P004", "standing"),
              ("P007", "lying"), ("P007", "standing")]

# 색 (dataviz 기준 팔레트, 밝은 배경)
SURFACE, TEXT, TEXT_2, GRID = "#ffffff", "#191919", "#666666", "#e6e6e6"
SERIES = ["#257de0", "#f47230", "#00b894"]   # 1 파랑 · 2 주황 · 3 청록
FONT = "Noto Sans CJK KR, Noto Sans KR, Malgun Gothic, Apple SD Gothic Neo, sans-serif"


def main() -> None:
    (OUT / "data").mkdir(exist_ok=True)
    (OUT / "charts").mkdir(exist_ok=True)
    evals = eval_curve()
    by_category = category_table()
    training = training_curve()
    write_csv("data/평가_성공률.csv", ["step", "성공", "판수", "성공률_%"], evals)
    write_csv("data/물건자세별_성공.csv",
              ["물건", "자세", "판수", "규칙", "규칙+v1", "RL_2000", "RL_4000", "RL_6000", "RL_8000",
               "RL8000_깊이보정_mm", "RL8000_힘비율"], by_category)
    write_csv("data/학습중_성공률.csv", ["구간_시작step", "구간_끝step", "판수", "성공률_%"], training)
    save_svg("charts/1_평가_성공률.svg", eval_chart(evals))
    save_svg("charts/2_물건자세별_성공률.svg", category_chart(by_category))
    save_svg("charts/3_학습중_성공률.svg", training_chart(training))
    print("완료:", OUT)


# ---- 수치 ------------------------------------------------------------------

def eval_rows(run: Path) -> dict[int, dict[tuple[str, str], dict]]:
    rows: dict[int, dict] = collections.defaultdict(dict)
    for line in (run / "eval_offsets.jsonl").open(encoding="utf-8"):
        entry = json.loads(line)
        rows[round(entry["timesteps"] / 1000) * 1000][(entry["product_id"], entry["pose"])] = entry
    return rows


def all_evals() -> dict[int, dict]:
    """2,000 · 4,000 은 첫 run, 6,000 · 8,000 은 이어 학습 run (이어 학습 시작 때 4,000 재평가는 뺌)."""
    first, resumed = eval_rows(FIRST_RUN), eval_rows(RESUMED_RUN)
    return {**{s: v for s, v in first.items() if s <= 4000}, **{s: v for s, v in resumed.items() if s > 4000}}


def eval_curve() -> list[list]:
    rows = []
    for step, cats in sorted(all_evals().items()):
        wins, total = sum(c["successes"] for c in cats.values()), sum(c["episodes"] for c in cats.values())
        rows.append([step, wins, total, round(100 * wins / total, 1)])
    return rows


def rule_successes(run_id: str) -> dict[tuple[str, str], tuple[int, int]]:
    db = sqlite3.connect(RUNS / "rl_results.sqlite")
    try:
        query = "SELECT product_id, pose, SUM(success), COUNT(*) FROM episodes WHERE run_id = ? GROUP BY 1, 2"
        return {(p, o): (s, n) for p, o, s, n in db.execute(query, (run_id,))}
    finally:
        db.close()


def category_table() -> list[list]:
    rule, rule_v1, evals = rule_successes(RULE_RUN), rule_successes(RULE_V1_RUN), all_evals()
    rows = []
    for key in CATEGORIES:
        last = evals[8000][key]
        rows.append([ITEM_NAMES[key[0]], POSE_NAMES[key[1]], rule[key][1], rule[key][0], rule_v1[key][0],
                     *(evals[s][key]["successes"] for s in (2000, 4000, 6000, 8000)),
                     round(last["depth_m"] * 1000, 1), round(last["force_ratio"], 2)])
    return rows


def training_episodes() -> list[dict]:
    first = [e for e in read_jsonl(FIRST_RUN / "episodes.jsonl") if e["kind"] == "train" and e["timesteps"] <= RESUME_STEP]
    resumed = [e for e in read_jsonl(RESUMED_RUN / "episodes.jsonl") if e["kind"] == "train"]
    return first + resumed


def training_curve(chunk: int = 500) -> list[list]:
    episodes = training_episodes()
    rows = []
    for start in range(0, len(episodes) - chunk + 1, chunk):
        part = episodes[start:start + chunk]
        rate = 100 * sum(e["reason"] == "success" for e in part) / len(part)
        rows.append([part[0]["timesteps"], part[-1]["timesteps"], len(part), round(rate, 1)])
    return rows


def read_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.open(encoding="utf-8")]


def write_csv(name: str, header: list[str], rows: list[list]) -> None:
    with (OUT / name).open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(header)
        writer.writerows(rows)


# ---- 그래프 (SVG) ------------------------------------------------------------

W, H = 760, 400
LEFT, RIGHT, TOP, BOTTOM = 64, 150, 56, 56


def svg_frame(title: str, body: str, width: int = W, height: int = H) -> str:
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
            f'viewBox="0 0 {width} {height}" font-family="{FONT}">'
            f'<rect width="{width}" height="{height}" fill="{SURFACE}"/>'
            f'<text x="{LEFT}" y="30" font-size="17" font-weight="600" fill="{TEXT}">{title}</text>{body}</svg>')


def y_axis(y_of, ticks, x0: float, x1: float, unit: str = "%") -> str:
    parts = []
    for t in ticks:
        y = y_of(t)
        parts.append(f'<line x1="{x0}" y1="{y:.1f}" x2="{x1}" y2="{y:.1f}" stroke="{GRID}" stroke-width="1"/>'
                     f'<text x="{x0 - 8}" y="{y + 4:.1f}" font-size="12" fill="{TEXT_2}" text-anchor="end">{t}{unit}</text>')
    return "".join(parts)


def reference_line(y: float, x0: float, x1: float, label: str, dash: str) -> str:
    return (f'<line x1="{x0}" y1="{y:.1f}" x2="{x1}" y2="{y:.1f}" stroke="{TEXT_2}" stroke-width="1.5" stroke-dasharray="{dash}"/>'
            f'<text x="{x1 + 8}" y="{y + 4:.1f}" font-size="12" fill="{TEXT_2}">{label}</text>')


def eval_chart(evals: list[list]) -> str:
    x0, x1, y0, y1 = LEFT, W - RIGHT, TOP + 10, H - BOTTOM
    lo, hi = 50, 80
    y_of = lambda v: y1 - (v - lo) / (hi - lo) * (y1 - y0)
    steps = [r[0] for r in evals]
    x_of = lambda s: x0 + (s - 0) / (max(steps)) * (x1 - x0)
    body = [y_axis(y_of, range(lo, hi + 1, 10), x0, x1)]
    body.append(reference_line(y_of(61), x0, x1, "규칙 61 %", "6 4"))
    body.append(reference_line(y_of(71), x0, x1, "규칙+보정 71 %", "2 3"))
    points = [(x_of(0), y_of(61))] + [(x_of(s), y_of(r[3])) for s, r in zip(steps, evals)]
    path = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    body.append(f'<polyline points="{path}" fill="none" stroke="{SERIES[0]}" stroke-width="2"/>')
    for (x, y), r in zip(points[1:], evals):
        body.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="{SERIES[0]}" stroke="{SURFACE}" stroke-width="2"/>'
                    f'<text x="{x:.1f}" y="{y - 12:.1f}" font-size="13" fill="{TEXT}" text-anchor="middle">{r[3]:.0f}%</text>')
    for s in [0] + steps:
        body.append(f'<text x="{x_of(s):.1f}" y="{y1 + 20}" font-size="12" fill="{TEXT_2}" text-anchor="middle">{s:,}</text>')
    body.append(f'<text x="{(x0 + x1) / 2}" y="{H - 10}" font-size="12" fill="{TEXT_2}" text-anchor="middle">'
                f'학습량 (판 수 = step)  ·  평가: 같은 시험 100판</text>')
    return svg_frame("잔차 RL 평가 성공률 (100판)", "".join(body))


def category_chart(rows: list[list]) -> str:
    names = ["규칙 (61 %)", "규칙+보정 v1 (71 %)", "잔차 RL 8,000 (72 %)"]
    columns = [3, 4, 8]
    width, height = 820, 420
    x0, x1, y0, y1 = LEFT, width - 40, TOP + 34, height - BOTTOM - 10
    y_of = lambda v: y1 - v / 100 * (y1 - y0)
    body = [y_axis(y_of, range(0, 101, 25), x0, x1)]
    group = (x1 - x0) / len(rows)
    bar = min(28, (group - 24) / 3 - 2)
    for i, row in enumerate(rows):
        center = x0 + group * (i + 0.5)
        for k, col in enumerate(columns):
            rate = 100 * row[col] / row[2]
            bx = center + (k - 1) * (bar + 2) - bar / 2
            top = y_of(rate)
            body.append(f'<path d="{bar_path(bx, top, bar, y1)}" fill="{SERIES[k]}"/>'
                        f'<text x="{bx + bar / 2:.1f}" y="{top - 5:.1f}" font-size="11" fill="{TEXT}" text-anchor="middle">{row[col]}</text>')
        body.append(f'<text x="{center:.1f}" y="{y1 + 18}" font-size="13" fill="{TEXT}" text-anchor="middle">{row[0]} {row[1]}</text>'
                    f'<text x="{center:.1f}" y="{y1 + 34}" font-size="11" fill="{TEXT_2}" text-anchor="middle">{row[2]}판</text>')
    lx = x0
    for k, name in enumerate(names):
        body.append(f'<rect x="{lx}" y="{TOP - 4}" width="12" height="12" rx="2" fill="{SERIES[k]}"/>'
                    f'<text x="{lx + 18}" y="{TOP + 6}" font-size="12" fill="{TEXT}">{name}</text>')
        lx += 190
    return svg_frame("물건 · 자세별 성공률 (막대 위 숫자 = 성공 판 수)", "".join(body), width, height)


def bar_path(x: float, top: float, width: float, base: float, r: float = 4) -> str:
    """윗모서리만 둥근 막대."""
    r = min(r, width / 2, max(0.0, base - top))
    return (f"M{x:.1f},{base:.1f} V{top + r:.1f} Q{x:.1f},{top:.1f} {x + r:.1f},{top:.1f} "
            f"H{x + width - r:.1f} Q{x + width:.1f},{top:.1f} {x + width:.1f},{top + r:.1f} V{base:.1f} Z")


def training_chart(rows: list[list]) -> str:
    x0, x1, y0, y1 = LEFT, W - RIGHT, TOP + 10, H - BOTTOM
    lo, hi = 30, 70
    y_of = lambda v: y1 - (v - lo) / (hi - lo) * (y1 - y0)
    last = rows[-1][1]
    x_of = lambda s: x0 + s / last * (x1 - x0)
    body = [y_axis(y_of, range(lo, hi + 1, 10), x0, x1)]
    points = [(x_of((r[0] + r[1]) / 2), y_of(r[3])) for r in rows]
    body.append(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in points)}" fill="none" stroke="{SERIES[0]}" stroke-width="2"/>')
    for (x, y), r in zip(points, rows):
        body.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" fill="{SERIES[0]}" stroke="{SURFACE}" stroke-width="2"/>')
    for (x, y), r in zip(points[::2], rows[::2]):
        body.append(f'<text x="{x:.1f}" y="{y - 10:.1f}" font-size="11" fill="{TEXT}" text-anchor="middle">{r[3]:.0f}%</text>')
    rx = x_of(RESUME_STEP)
    body.append(f'<line x1="{rx:.1f}" y1="{y0}" x2="{rx:.1f}" y2="{y1}" stroke="{TEXT_2}" stroke-width="1" stroke-dasharray="4 4"/>'
                f'<text x="{rx + 6:.1f}" y="{y0 + 12}" font-size="11" fill="{TEXT_2}">재부팅 후 이어 학습</text>')
    for s in range(0, last + 1, 2000):
        body.append(f'<text x="{x_of(s):.1f}" y="{y1 + 20}" font-size="12" fill="{TEXT_2}" text-anchor="middle">{s:,}</text>')
    body.append(f'<text x="{(x0 + x1) / 2}" y="{H - 10}" font-size="12" fill="{TEXT_2}" text-anchor="middle">'
                f'학습량 (판 수)  ·  500판씩 묶은 성공률, 탐색 노이즈 포함이라 평가보다 낮음</text>')
    return svg_frame("학습 중 성공률 (500판 단위)", "".join(body))


def save_svg(name: str, svg: str) -> None:
    (OUT / name).write_text(svg, encoding="utf-8")


if __name__ == "__main__":
    main()
