"""RL 종합 문서용 그림(png) · 표(csv) 만들기.

입력: 노트북 · 맥 RL 기록 DB (sqlite), 잔차 2차 run 폴더 (eval_offsets.jsonl, episodes.jsonl).
출력: ../그림/*.png, ../표/*.csv
실행: python3 make_figures.py   (matplotlib, 한글 폰트 Noto Sans CJK KR 필요)
"""

from __future__ import annotations

import csv
import json
import os
import sqlite3
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import matplotlib.ticker  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parents[1]
FIG_DIR, TABLE_DIR = OUT / "그림", OUT / "표"

MAC_DB = REPO / "cobot2_mac_results_2026-12-03/cobot2_rl_runs/rl_results_mac.sqlite"
LAPTOP_DB = Path(os.path.expanduser("~/cobot2_rl_runs/rl_results.sqlite"))
RESIDUAL2_RUN = REPO / "cobot2_mac_results_2026-12-03/cobot2_rl_runs/2026-12-03_0023_residual7"
RESIDUAL1_RUNS = ("2026-12-02_1023_residual", "2026-12-02_1308_residual")

RULE_V16_7 = "2026-12-02_2312_rule_residual7"
POLICY_RES2 = "2026-12-03_0109_policy_residual7"

PRODUCT_NAMES = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸", "P004": "다이제",
                 "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}
POSE_NAMES = {"end": "세움(끝면)", "flat": "눕힘(넓은면)", "side": "옆면", "standing": "세움",
              "lying": "누움"}
REASON_NAMES = {"success": "성공", "unstable": "손안 불안정", "missed": "빈손 닫기",
                "knocked": "밀침·넘어뜨림", "time_limit": "시간 초과", "dropped": "떨어뜨림",
                "wrist_force": "손목 힘 초과", "unreachable": "도달 불가"}

RULE_COLOR, RL_COLOR, MUTED = "#9c9c9c", "#257de0", "#666666"
TEXT, GRID = "#191919", "#e5e5e5"


@dataclass(frozen=True)
class BaselineStep:
    version: str
    change: str
    run_3: str | None
    run_7: str | None
    db: Path


BASELINE_STEPS = (
    BaselineStep("v0", "공통 기준선: 팀원 잡기 방식, 조임 2 mm, 손끝 206~234", "2026-12-02_1016_rule_residual", None, LAPTOP_DB),
    BaselineStep("v1", "비틀림 마찰 무작위 + 실물 쥐는 힘(robot.yaml)", "2026-12-02_1641_rule_residual", None, LAPTOP_DB),
    BaselineStep("v1.1", "손끝 길이 203~209 + 손끝 보정 open", "2026-12-02_1829_rule_residual", "2026-12-02_1831_rule_residual7", MAC_DB),
    BaselineStep("v1.2", "상자 yaw 다시 맞춤", "2026-12-02_1908_rule_residual", "2026-12-02_1909_rule_residual7", MAC_DB),
    BaselineStep("v1.3", "닫기 시작하면 끝까지", "2026-12-02_2119_rule_residual", "2026-12-02_2120_rule_residual7", MAC_DB),
    BaselineStep("v1.4", "기울이기 전 0°에서 잠금", "2026-12-02_2144_rule_residual", "2026-12-02_2145_rule_residual7", MAC_DB),
    BaselineStep("v1.5", "카메라 = 실물 Hand-Eye 자리", "2026-12-02_2237_rule_residual", "2026-12-02_2239_rule_residual7", MAC_DB),
    BaselineStep("v1.6", "카메라 화면에 다 보이는 배치만 (평가 판 구성 바뀜)", "2026-12-02_2321_rule_residual", RULE_V16_7, MAC_DB),
)


# ---------- 데이터 읽기 ----------

def query(db: Path, sql: str, params: tuple = ()) -> list[tuple]:
    with sqlite3.connect(db) as conn:
        return list(conn.execute(sql, params))


def success_count(db: Path, run_id: str) -> tuple[int, int]:
    (total, wins), = query(db, "select count(*), sum(success) from episodes where run_id=?", (run_id,))
    return int(wins), int(total)


def episodes(db: Path, run_id: str) -> list[dict]:
    rows = query(db, "select product_id, pose, success, reason from episodes where run_id=? order by id", (run_id,))
    return [dict(product=p, pose=s, success=bool(w), reason=r) for p, s, w, r in rows]


def paired_episodes() -> list[tuple[dict, dict]]:
    """규칙 · 정책 평가는 같은 seed 순서로 돌았다 → 같은 순번끼리 짝. 물건 · 자세가 다르면 멈춘다."""
    pairs = list(zip(episodes(MAC_DB, RULE_V16_7), episodes(MAC_DB, POLICY_RES2)))
    mismatched = [i for i, (a, b) in enumerate(pairs) if (a["product"], a["pose"]) != (b["product"], b["pose"])]
    if mismatched:
        raise ValueError(f"짝이 안 맞는 판: {mismatched[:5]}")
    return pairs


def read_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def label(product: str, pose: str) -> str:
    return f"{PRODUCT_NAMES[product]} {POSE_NAMES.get(pose, pose)}"


# ---------- 공통 그리기 ----------

def setup_style() -> None:
    plt.rcParams.update({
        # NotoSansCJK-Regular.ttc 하나에 한글 포함. matplotlib 은 이 파일을 "JP" 이름으로 등록한다
        "font.family": "Noto Sans CJK JP", "axes.unicode_minus": False, "font.size": 10,
        "axes.edgecolor": GRID, "axes.labelcolor": TEXT, "xtick.color": MUTED, "ytick.color": MUTED,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
        "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150,
    })


def save(fig, name: str) -> None:
    fig.tight_layout()
    fig.savefig(FIG_DIR / name, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def write_csv(name: str, header: list[str], rows: list[list]) -> None:
    with open(TABLE_DIR / name, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


# ---------- 1. 기준선 계단 ----------

def make_baseline_staircase() -> None:
    rows, rate3, rate7 = [], [], []
    for step in BASELINE_STEPS:
        r3 = success_count(step.db, step.run_3) if step.run_3 else None
        r7 = success_count(MAC_DB, step.run_7) if step.run_7 else None
        rate3.append(100 * r3[0] / r3[1] if r3 else None)
        rate7.append(100 * r7[0] / r7[1] if r7 else None)
        rows.append([step.version, step.change, fmt_count(r3), step.run_3 or "", fmt_count(r7), step.run_7 or ""])
    write_csv("1_기준선_버전별_성공률.csv",
              ["버전", "바꾼 것", "3종 (100판)", "3종 run", "7종 (300판)", "7종 run"], rows)
    draw_staircase([s.version for s in BASELINE_STEPS], rate3, rate7)


def fmt_count(count: tuple[int, int] | None) -> str:
    return f"{count[0]}/{count[1]} ({100 * count[0] / count[1]:.0f} %)" if count else ""


def draw_staircase(versions: list[str], rate3: list, rate7: list) -> None:
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    x = range(len(versions))
    ax.plot(x, rate3, color=RULE_COLOR, lw=2, marker="o", ms=7, label="규칙 3종 (100판)")
    xs7 = [i for i, v in enumerate(rate7) if v is not None]
    ax.plot(xs7, [rate7[i] for i in xs7], color=TEXT, lw=2, marker="s", ms=7, label="규칙 7종 (300판)")
    rl_points = [(0, 73, "잔차 RL 1차 73 %\n(3종, v0 위)"), (0, 61, "일반 PPO 61 %"),
                 (len(versions) - 1, 283 / 3, "잔차 RL 2차 94 %\n(7종, v1.6 위)")]
    for i, (xi, y, text) in enumerate(rl_points):
        ax.scatter([xi], [y], marker="*", s=220, color=RL_COLOR, zorder=5,
                   edgecolor="white", linewidth=1.5, label="RL 정책" if i == 0 else None)
        ax.annotate(text, (xi, y), xytext=(10, -4 if i != 1 else -14), textcoords="offset points",
                    color=TEXT, fontsize=9, va="center")
    ax.set_xticks(list(x), versions)
    ax.set_ylim(50, 100)
    ax.set_ylabel("성공률 (%)")
    ax.set_xlabel("시뮬 기준선 버전 (같은 버전끼리만 비교)")
    ax.text(len(versions) - 1, 58, "※ v1.6: 카메라 화면에 다 보이는 배치만 평가 (판 구성 바뀜)",
            ha="right", fontsize=8.5, color=MUTED)
    ax.set_title("시뮬을 실물에 맞추며 규칙 3종 61 → 84 %, 7종 80 → 91 %. 잔차 RL 2차는 그 위에 +3 %p",
                 loc="left", fontsize=11, color=TEXT)
    ax.legend(frameon=False, loc="upper left")
    save(fig, "1_기준선_계단.png")


# ---------- 2. 물건 · 자세별 성공률 ----------

def make_per_pose() -> None:
    stats: dict[tuple[str, str], list[int]] = {}
    for rule, policy in paired_episodes():
        entry = stats.setdefault((rule["product"], rule["pose"]), [0, 0, 0])
        entry[0] += 1
        entry[1] += rule["success"]
        entry[2] += policy["success"]
    keys = sorted(stats)
    write_csv("2_물건자세별_성공률.csv", ["물건", "자세", "판 수", "규칙 성공", "정책 성공", "차이"],
              [[PRODUCT_NAMES[p], POSE_NAMES.get(s, s), n, r, q, q - r] for (p, s), (n, r, q) in
               ((k, stats[k]) for k in keys)])
    draw_dumbbell(keys, stats)


def draw_dumbbell(keys: list, stats: dict) -> None:
    fig, ax = plt.subplots(figsize=(8, 6.2))
    for y, key in enumerate(reversed(keys)):
        n, rule, policy = stats[key]
        r_pct, p_pct = 100 * rule / n, 100 * policy / n
        ax.plot([r_pct, p_pct], [y, y], color=GRID, lw=3, zorder=1)
        ax.scatter([r_pct], [y], color=RULE_COLOR, s=60, zorder=2, label="규칙 v1.6" if y == 0 else None)
        ax.scatter([p_pct], [y], color=RL_COLOR, s=60, zorder=3, label="잔차 RL 2차" if y == 0 else None)
        ax.text(104, y, f"{rule}→{policy} / {n}", va="center", fontsize=8.5, color=MUTED)
    ax.set_yticks(range(len(keys)), [label(*k) for k in reversed(keys)])
    ax.set_xlim(40, 102)
    ax.set_xlabel("성공률 (%)")
    ax.set_title("물건 · 자세별 성공률 (같은 300판, 오른쪽 = 성공 수 규칙→정책 / 판 수)",
                 loc="left", fontsize=11, color=TEXT)
    ax.legend(frameon=False, loc="lower left")
    save(fig, "2_물건자세별_성공률.png")


# ---------- 3. 실패 원인 ----------

def make_failure_reasons() -> None:
    pairs = paired_episodes()
    rule = Counter(r["reason"] for r, _ in pairs if not r["success"])
    policy = Counter(p["reason"] for _, p in pairs if not p["success"])
    reasons = sorted(set(rule) | set(policy), key=lambda k: -(rule[k] + policy[k]))
    write_csv("3_실패원인.csv", ["원인", "규칙 v1.6", "잔차 RL 2차"],
              [[REASON_NAMES.get(k, k), rule[k], policy[k]] for k in reasons])
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    ys = range(len(reasons))
    height = 0.36
    ax.barh([y + height / 2 + 0.01 for y in ys], [rule[k] for k in reasons], height, color=RULE_COLOR, label=f"규칙 v1.6 (실패 {sum(rule.values())})")
    ax.barh([y - height / 2 - 0.01 for y in ys], [policy[k] for k in reasons], height, color=RL_COLOR, label=f"잔차 RL 2차 (실패 {sum(policy.values())})")
    for y, k in zip(ys, reasons):
        ax.text(rule[k] + 0.3, y + height / 2, str(rule[k]), va="center", fontsize=8.5, color=MUTED)
        ax.text(policy[k] + 0.3, y - height / 2, str(policy[k]), va="center", fontsize=8.5, color=MUTED)
    ax.set_yticks(list(ys), [REASON_NAMES.get(k, k) for k in reasons])
    ax.invert_yaxis()
    ax.set_xlabel("실패 판 수 (300판 중)")
    ax.set_title("실패 원인: 남은 실패의 대부분은 '손안 불안정' (세운 오레오)", loc="left", fontsize=11, color=TEXT)
    ax.legend(frameon=False, loc="lower right")
    save(fig, "3_실패원인.png")


# ---------- 4. 짝 비교 2×2 ----------

def make_paired_table() -> None:
    outcome = Counter((r["success"], p["success"]) for r, p in paired_episodes())
    grid = [[outcome[(True, True)], outcome[(True, False)]], [outcome[(False, True)], outcome[(False, False)]]]
    write_csv("4_짝비교_2x2.csv", ["", "정책 성공", "정책 실패"],
              [["규칙 성공", grid[0][0], grid[0][1]], ["규칙 실패", grid[1][0], grid[1][1]]])
    fig, ax = plt.subplots(figsize=(5.2, 3.6))
    shades = [["#f2f2f2", "#fbe3d6"], ["#d6e6f9", "#f2f2f2"]]
    notes = [["둘 다 성공", "정책만 실패 (나빠짐)"], ["정책만 성공 (좋아짐)", "둘 다 실패"]]
    for row in range(2):
        for col in range(2):
            ax.add_patch(plt.Rectangle((col, 1 - row), 0.98, 0.98, color=shades[row][col]))
            ax.text(col + 0.49, 1 - row + 0.58, str(grid[row][col]), ha="center", fontsize=20, color=TEXT)
            ax.text(col + 0.49, 1 - row + 0.28, notes[row][col], ha="center", fontsize=9, color=MUTED)
    ax.set_xlim(0, 2)
    ax.set_ylim(0, 2)
    ax.set_xticks([0.49, 1.49], ["정책 성공", "정책 실패"])
    ax.set_yticks([1.49, 0.49], ["규칙 성공", "규칙 실패"])
    ax.tick_params(length=0)
    ax.grid(False)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.set_title(f"같은 300판 짝 비교: 좋아짐 {grid[1][0]} · 나빠짐 {grid[0][1]} (McNemar 정확 검정 p = 0.003)",
                 loc="left", fontsize=10, color=TEXT)
    save(fig, "4_짝비교_2x2.png")


# ---------- 5. 정책이 배운 보정값 ----------

OFFSET_PANELS = (  # (열 이름, 제목, 단위 변환, 상한(+), 하한(−))
    ("depth_m", "깊이 (mm, + 더 깊게)", 1000, 20, -5),
    ("side_m", "옆 (mm)", 1000, 5, -5),
    ("tilt_rad", "기울기 (°)", 57.2958, 10, -10),
    ("force_shift", "힘 비율 변화", 1, 0.3, -0.3),
)


def make_offsets() -> None:
    rows = read_jsonl(RESIDUAL2_RUN / "eval_offsets.jsonl")
    last = max(r["timesteps"] for r in rows)
    final = sorted((r for r in rows if r["timesteps"] == last), key=lambda r: (r["product_id"], r["pose"]))
    write_csv("5_정책보정값_물건자세별.csv",
              ["물건", "자세", "평가 판", "성공", "깊이 mm", "옆 mm", "기울기 °", "힘 비율"],
              [[PRODUCT_NAMES[r["product_id"]], POSE_NAMES.get(r["pose"], r["pose"]), r["episodes"], r["successes"],
                round(r["depth_m"] * 1000, 1), round(r["side_m"] * 1000, 1),
                round(r["tilt_rad"] * 57.2958, 1), round(r["force_shift"], 2)] for r in final])
    draw_offsets(final, last)


def draw_offsets(final: list[dict], timesteps: int) -> None:
    fig, axes = plt.subplots(1, 4, figsize=(11, 5.4), sharey=True)
    names = [label(r["product_id"], r["pose"]) for r in final]
    ys = range(len(final))
    for ax, (key, title, scale, upper, lower) in zip(axes, OFFSET_PANELS):
        values = [r[key] * scale for r in final]
        at_limit = [abs(v - upper) < 0.02 * upper for v in values]
        ax.axvline(0, color=MUTED, lw=1)
        for limit in (upper, lower):
            ax.axvline(limit, color="#ec4647", lw=1, ls="--")
        ax.scatter(values, ys, s=40, color=[TEXT if hit else RL_COLOR for hit in at_limit], zorder=3)
        ax.set_title(title, fontsize=10, color=TEXT)
        ax.set_xlim(lower * 1.25, upper * 1.25)
    axes[0].set_yticks(list(ys), names)
    axes[0].invert_yaxis()
    fig.suptitle(f"잔차 RL 2차가 고른 보정값 (평가 평균, {timesteps:,}판 학습) — 빨간 점선 = 시뮬 상한, 검은 점 = 상한에 닿음",
                 x=0.01, ha="left", fontsize=11, color=TEXT)
    save(fig, "5_정책보정값.png")


# ---------- 6. 보상 · 패널티 · 제약 표 ----------

def make_reward_tables() -> None:
    write_csv("6a_보상패널티.csv", ["항목", "값", "언제", "적용"], [
        ["접근 진척", "+5 / m", "손끝이 물건에 가장 가까웠던 거리를 줄인 만큼", "접근 RL 2차~"],
        ["잡음", "+1", "처음 잡힘", "전체"],
        ["들고 유지", "+3", "들고 2 s 유지 · 옮기기까지 안 떨어뜨림", "전체"],
        ["성공", "+10", "흔든 뒤 손안 기울기 ≤ 5°, 미끄러짐 ≤ 3 mm", "전체"],
        ["스텝마다", "−0.01", "매 스텝", "전체"],
        ["쥐는 힘", "−0.1 / N", "판 끝에 한 번", "전체"],
        ["밀침 · 넘어뜨림", "−5", "잡기 전 물건을 밀거나 넘어뜨림 (손끝 접촉은 봐줌)", "접근 RL 2차~"],
        ["손목 힘 초과", "−5", "부딪힘 (30 N)", "전체"],
        ["도달 불가", "−5 (끝) / −0.1 (스텝)", "IK 로 못 가는 이동 5번 연속", "전체"],
        ["떨어뜨림", "−3", "들다가 떨어뜨림", "전체"],
        ["빈손 닫기", "−5", "손가락이 안 닿은 채 닫고 들어 봄", "12-02~"],
        ["미끄러짐", "−1 / mm", "흔든 뒤 손안 이동 mm", "잔차 2차"],
        ["시간 초과", "−3", "max_steps 까지 못 끝냄", "일반 PPO · 잔차 2차"],
    ])
    write_csv("6b_잔차RL_1차2차_설계.csv", ["구분", "1차 (12-02, 3종, v0)", "2차 (12-03, 7종, v1.6)", "바꾼 이유"], [
        ["정책 구조", "판마다 결정 1번, 규칙이 실행, 정책은 보정값만", "같음", "처음부터 배우는 PPO 는 61 % = 규칙과 같음"],
        ["관측", "37칸 (카메라로 잰 크기 · 자세, 정답값 없음)", "같음", ""],
        ["행동", "7칸 중 4개 사용: 깊이 · 옆 · 기울기 · 힘", "같음", ""],
        ["깊이 범위", "+10 / −5 mm", "+20 / −5 mm", "세운 다이제를 윗면 20 mm 만 쥐어 돌아감 [추정]"],
        ["옆 · 기울기", "±5 mm · ±10°", "같음", ""],
        ["힘", "40~100 %", "실물 grip_force_n ± 0.3 비율", "실물 힘에 맞춤"],
        ["보상", "판 보상 합 (6a)", "판 보상 합 − 미끄러짐 1/mm − 시간 초과 3", "성공/불안정 두 칸으론 덜 미끄러지기를 못 배움, 버티기 꼼수 막기"],
        ["PPO", "n_steps 64, std 1.0, [128,128]", "n_steps 16, batch 80, std 0.5, [128,128]", "2,560판에 4번만 갱신, std 1.0 이면 보정이 끝까지 튐"],
        ["학습량", "약 9,500판 (2번 이어 학습, 노트북)", "6,000판 (맥 10 env, seed 0 한 번)", ""],
        ["결과", "73/100 (규칙 v0 61)", "283/300 (규칙 v1.6 272)", ""],
        ["짝 비교", "15 : 3, p = 0.008", "12 : 1, p = 0.003", ""],
        ["배운 것", "누운 둥근 물건 +10 mm (상한) = 빠진 손끝 보정", "세운 · 옆 물건 깊이 +14~+20 mm", ""],
        ["주의", "+10 mm 만 규칙에 넣은 v1 규칙 71 % vs RL 73 %: 5 : 3, p = 0.73", "깊이 상한(+20)에 닿음, seed 1회", ""],
    ])


# ---------- 덤: 잔차 학습 곡선 ----------

def make_learning_curve() -> None:
    evals = [(r[0], r[1], r[2]) for r in query(MAC_DB, "select timesteps, sum(episodes), sum(successes) from evals "
                                                         "where run_id=? group by timesteps order by timesteps",
                                                         ("2026-12-03_0023_residual7",))]
    train = read_jsonl(RESIDUAL2_RUN / "episodes.jsonl")
    rolling = rolling_success([r["reason"] == "success" for r in train if r["kind"] == "train"], window=300)
    write_csv("7_잔차2차_평가곡선.csv", ["학습 판", "평가 판", "성공"], [list(e) for e in evals])
    fig, ax = plt.subplots(figsize=(7.5, 3.8))
    window_full = range(300, len(rolling))
    ax.plot(window_full, [rolling[i] for i in window_full], color=RL_COLOR, lw=1.5, alpha=0.6,
            label="학습 중 성공률 (최근 300판, 탐색 잡음 포함)")
    ax.plot([e[0] for e in evals], [100 * e[2] / e[1] for e in evals], color=RL_COLOR, lw=2, marker="o", ms=8,
            label="평가 성공률 (100판)")
    ax.axhline(100 * 272 / 300, color=RULE_COLOR, lw=2, ls="--", label="규칙 v1.6 (91 %)")
    ax.set_ylim(70, 100)
    ax.set_xlabel("학습 판 수 (한 판 = 결정 1번)")
    ax.set_ylabel("성공률 (%)")
    ax.set_title("잔차 RL 2차 학습 곡선 (7종, 기준선 v1.6)", loc="left", fontsize=11, color=TEXT)
    ax.legend(frameon=False, loc="lower right")
    save(fig, "6_잔차2차_학습곡선.png")


def rolling_success(flags: list[bool], window: int) -> list[float]:
    out, wins = [], 0
    for i, flag in enumerate(flags):
        wins += flag - (flags[i - window] if i >= window else 0)
        out.append(100 * wins / min(i + 1, window))
    return out


# ---------- 7. 실패한 시도와 잔차 RL 비교 ----------

@dataclass(frozen=True)
class Attempt:
    title: str
    db: Path
    run_ids: tuple[str, ...]
    rule_run: str
    x_label: str


ATTEMPTS = (
    Attempt("① 접근 RL 1차 (7종, 매 스텝 결정)", LAPTOP_DB, ("2026-12-01_1943_approach",), "2026-12-01_1942_rule", "학습 결정 수"),
    Attempt("② 커리큘럼 PPO (3종, 시작 높이 단계)", LAPTOP_DB, ("2026-12-01_2328_approach",), "2026-12-01_2319_rule", "학습 결정 수"),
    Attempt("③ 일반 PPO (3종, 맥)", MAC_DB, ("2026-12-02_1159_ppo",), "2026-12-02_1103_rule_residual", "학습 결정 수"),
    Attempt("④ 잔차 RL 1차 (3종, 판마다 1번)", LAPTOP_DB, RESIDUAL1_RUNS, "2026-12-02_1016_rule_residual", "학습 판 수"),
)


def eval_curve(attempt: Attempt) -> list[tuple[int, float]]:
    marks = ",".join("?" * len(attempt.run_ids))
    rows = query(attempt.db, f"select timesteps, sum(episodes), sum(successes) from evals where run_id in ({marks}) "
                             "group by run_id, timesteps order by timesteps", attempt.run_ids)
    return [(int(t), 100 * w / n) for t, n, w in rows]


def thousands(value: float, _position) -> str:
    return f"{value / 1000:g}k" if value >= 1000 else f"{value:g}"


def make_failed_attempts() -> None:
    fig, axes = plt.subplots(1, len(ATTEMPTS), figsize=(13, 3.6), sharey=True)
    table = []
    for ax, attempt in zip(axes, ATTEMPTS):
        curve = eval_curve(attempt)
        wins, total = success_count(attempt.db, attempt.rule_run)
        rule_pct = 100 * wins / total
        ax.axhline(rule_pct, color=RULE_COLOR, lw=2, ls="--", label=f"규칙 {rule_pct:.0f} %")
        ax.plot([t for t, _ in curve], [v for _, v in curve], color=RL_COLOR, lw=2, marker="o", ms=5, label="RL 평가")
        ax.set_title(attempt.title, fontsize=9.5, color=TEXT, loc="left")
        ax.set_xlabel(attempt.x_label, fontsize=9)
        ax.set_ylim(-3, 100)
        ax.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(thousands))
        ax.legend(frameon=False, fontsize=8.5, loc="upper left")
        table += [[attempt.title, t, round(v, 1), round(rule_pct, 1)] for t, v in curve]
    axes[0].set_ylabel("평가 성공률 (%)")
    fig.suptitle("처음부터 배우는 RL 은 0 % 또는 규칙 수준에 멈춤 → 규칙 위에 보정만 배우는 잔차 RL 로 바꿈",
                 x=0.01, ha="left", fontsize=11, color=TEXT)
    write_csv("8_실패한시도_평가곡선.csv", ["시도", "학습량", "평가 성공률 %", "같은 설정 규칙 %"], table)
    save(fig, "7_실패한시도_학습곡선.png")


def main() -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    TABLE_DIR.mkdir(parents=True, exist_ok=True)
    setup_style()
    make_baseline_staircase()
    make_per_pose()
    make_failure_reasons()
    make_paired_table()
    make_offsets()
    make_reward_tables()
    make_learning_curve()
    make_failed_attempts()
    print("완료:", sorted(p.name for p in FIG_DIR.iterdir()), sorted(p.name for p in TABLE_DIR.iterdir()))


if __name__ == "__main__":
    main()
