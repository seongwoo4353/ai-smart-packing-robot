#!/usr/bin/env python3
"""학습 기록 보기 (2026-12-02). 도는 중에도 읽기만 한다 (로봇 · ROS 없이).

  status.py              지금 점수 규칙(item_v3) 기록: 진행 · 최근 에포크 · 실패 원인 · 갱신 지표 · 평가
  status.py --all        예전 규칙 기록도 함께
  status.py --last 30    최근 에포크 30개
  watch -n 30 status.py  30초마다 새로 보기
"""
import argparse
import collections
import json
import sys
from pathlib import Path

RUNS = Path(__file__).resolve().parents[1] / "runs"
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ws/src/packing_planner"))


def rows(name):
    f = RUNS / name
    out = []
    if f.is_file():
        for line in f.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:                 # 쓰는 중인 마지막 줄
                pass
    return out


def linked(v):
    try:
        from packing_planner.phase2_reward import LINKED
        return list(LINKED) if v in LINKED else [v]
    except ImportError:
        return [v]


def version():
    try:
        from packing_planner.phase2_reward import VERSION
        return VERSION
    except ImportError:
        return "item_v3"


HEIGHT = {"P001": 25, "P002": 52, "P003": 12, "P004": 106, "P005": 35, "P006": 129, "P007": 121}   # mongo_seed 높이 (mm)


def first_is_tall(r):
    """첫 번째로 집은 물건이 키 큰 것(100 mm 이상)인지. 계획 기록이 없으면 None."""
    g = r.get("grasp") or []
    ids = {t.get("id"): t.get("product_id") for t in (r.get("plan_items") or [])}
    pid = ids.get(g[0]["id"]) if g and ids else None
    if pid is None and g:
        z = g[0].get("xyz_mm", [0, 0, 0])[2]                         # 집는 높이 = 물건 가운데 높이 → 작업대 34.5 + 높이/2
        return (z - 34.5) * 2 >= 100
    return None if pid is None else HEIGHT.get(pid, 0) >= 100


def items_of(r):
    """주문한 물건 수 (조합 글자에서)."""
    n = 0
    for part in (r.get("combo") or "").split(" + "):
        w = part.split()
        if w and w[-1].endswith("개") and w[-1][:-1].isdigit():
            n += int(w[-1][:-1])
    return n or len(r.get("points") or [])


def cause_of(r):
    if r.get("end") == "ORDER_DONE" and r.get("all_loaded"):
        return "다 담음"
    parts = r.get("parts") or []
    bad = [p for p in parts if p.get("cause")]
    if bad:
        p = bad[-1]
        kind = p.get("grasp") or ("멈춤" if r.get("end") == "ORDER_CANCELLED" else r.get("end", "?"))
        return f"{'외부' if p['cause'] == 'external' else '정책'}:{kind}"
    if r.get("left"):
        return f"일부 적재 (못 담음 {r['left']})"
    return r.get("end", "?")


def trend(xs):
    """앞 3개 평균 → 뒤 3개 평균 (갱신이 6번 미만이면 None)."""
    xs = [x for x in xs if x is not None]
    if len(xs) < 6:
        return None
    return sum(xs[:3]) / 3, sum(xs[-3:]) / 3


def learning_checks(ups):
    """정책이 배우는 중인지 (2026-12-02): 엔트로피는 천천히 ↓, 놓기 점수 ↑, 가치망 오차 ↓."""
    ent = trend([(u.get("entropy") or [None, None])[1] for u in ups])
    place = trend([u.get("place_points") for u in ups])
    vloss = trend([u.get("value_loss") for u in ups])
    if not ent:
        print("   배우는 중인지: 갱신 6번 뒤부터 판단 (앞 3번 평균 → 뒤 3번 평균)")
        return
    def mark(ok, warn=False):
        return "좋음" if ok else ("주의" if warn else "아직")
    e0, e1 = ent
    p0, p1 = place or (0, 0)
    v0, v1 = vloss or (0, 0)
    print(f"   배우는 중인지 (앞 3번 → 뒤 3번 갱신 평균):")
    print(f"     엔트로피 {e0:.2f} → {e1:.2f}: {mark(0.05 <= e0 - e1 and e1 >= 1.0, e1 < 1.0)}"
          f"{'  ※ 1.0 아래 = 탐색이 일찍 끝남' if e1 < 1.0 else ''}")
    print(f"     놓기 점수 {p0:.2f} → {p1:.2f}: {mark(p1 > p0)}")
    print(f"     가치망 오차 {v0:.2f} → {v1:.2f}: {mark(v1 < v0)}")


def window_report(learned, size=40):
    """40 에포크 구간별: 첫 물건이 키 큰 것인 비율 · 하나라도 담음 · 다 담음. 다 담음이 오르는데 순서가 그대로면 순서 보상 검토."""
    rows = []
    for i in range(0, len(learned), size):
        g = learned[i:i + size]
        tall = [r for r in g if first_is_tall(r)]
        rows.append((i + 1, i + len(g), len(tall) / len(g), sum(r.get("loaded", 0) > 0 for r in g) / len(g),
                     sum(bool(r.get("all_loaded")) for r in g) / len(g)))
    print(f"   {size} 에포크 구간별: {'구간':>9} {'키 큰 것 먼저':>12} {'하나라도 담음':>12} {'다 담음':>8}")
    for a, b, tall, anyr, ok in rows:
        print(f"   {'':16}{a:>4}-{b:<4} {tall:>12.0%} {anyr:>12.0%} {ok:>8.0%}")
    full = [x for x in rows if x[1] - x[0] + 1 == size]
    if len(full) >= 3:                                              # 최근 120 에포크 (3 구간)
        f, l = full[-3], full[-1]
        if l[4] - f[4] >= 0.10 and abs(l[2] - f[2]) < 0.10:
            print("   ※ 다 담음은 오르는데 '키 큰 것 먼저' 비율이 그대로 → 순서 보상(B7) 조정 검토")


def pair_report(ev):
    """평가끼리 같은 조합(같은 장면)을 짝지어 점수 차이: 평균 차이 ± 2 x 오차. 설정(인식 · 고장 · 집기 도움)이 같은 평가끼리만."""
    labels = list(dict.fromkeys(r.get("eval") for r in ev))
    if len(labels) < 2:
        return
    def key(r):
        return r.get("combo_index") if r.get("combo_index") is not None else r.get("combo")
    def table(label):
        return {key(r): r for r in ev if r.get("eval") == label}
    def setting(label):
        s = next((r.get("settings") for r in ev if r.get("eval") == label and r.get("settings")), None)
        return json.dumps(s, sort_keys=True) if s else None
    print("   짝 비교 (같은 조합 · 같은 장면, 앞 평가 대비):")
    for prev, cur in zip(labels, labels[1:]):
        if setting(prev) != setting(cur):
            print(f"     {prev} → {cur}: 설정이 달라 비교하지 않음 ({setting(prev)} / {setting(cur)})")
            continue
        a, b = table(prev), table(cur)
        common = [k for k in a if k in b and a[k].get("reward") is not None and b[k].get("reward") is not None]   # 둘 다 점수가 있는 조합만
        d = [b[k]["reward"] - a[k]["reward"] for k in common]
        if len(d) < 3:
            print(f"     {prev} → {cur}: 짝 {len(d)}개 (3개 미만이라 판단 안 함)")
            continue
        mean = sum(d) / len(d)
        se = (sum((x - mean) ** 2 for x in d) / (len(d) - 1)) ** 0.5 / len(d) ** 0.5
        verdict = "개선" if mean - 2 * se > 0 else "악화" if mean + 2 * se < 0 else "차이 없음 (잡음 범위)"
        la, lb = (sum(t[k].get("loaded", 0) for k in common) for t in (a, b))
        print(f"     {prev} → {cur}: 짝 {len(d)}개 · 점수 차이 {mean:+.1f} ± {2 * se:.1f} → {verdict} · 담은 수 {la} → {lb}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--last", type=int, default=12)
    a = ap.parse_args()
    v = version()
    loop = rows("loop_log.jsonl")
    vs = linked(v)                                                      # v5 는 v4 와 이어서 (2026-12-03)
    mine = loop if a.all else [r for r in loop if r.get("score_version") in vs or (not r.get("learned") and r.get("time", "") >= min(
        (x["time"] for x in loop if x.get("score_version") in vs), default="9"))]
    code = next((r.get("code") for r in reversed(mine) if r.get("code")), None)
    if code and not a.all:                                              # 같은 빌드(학습에 영향을 주는 코드 번호)만 (2026-12-02)
        mine = [r for r in mine if r.get("code") == code]
    learned = [r for r in mine if r.get("learned")]
    goal = (RUNS / "auto_goal").read_text().strip() if (RUNS / "auto_goal").is_file() else "-"
    total_learned = sum(bool(r.get("learned")) for r in loop)
    print(f"== 진행 (점수 규칙 {v if not a.all else '전체'}, 코드 {code if not a.all else '전체'})")
    print(f"   배운 에포크 {len(learned)}개 (전체 {total_learned} / 목표 {goal}) · 시도 {len(mine)}번 · 마지막 {mine[-1]['time'] if mine else '-'}")
    if learned:
        ok = [r for r in learned if r.get("all_loaded")]
        print(f"   다 담음 {len(ok)}/{len(learned)} ({100 * len(ok) // len(learned)}%) · 평균 점수 {sum(r['reward'] for r in learned) / len(learned):+.1f}"
              f" · 물건당 {sum(r['reward'] / max(1, len(r.get('points') or [1])) for r in learned) / len(learned):+.1f}")
        tall = [r for r in learned if first_is_tall(r)]
        low = [r for r in learned if first_is_tall(r) is False]
        rate = lambda g: f"{sum(r.get('loaded', 0) > 0 for r in g)}/{len(g)}" if g else "-"
        print(f"   첫 물건이 키 큰 것(100 mm 이상): {len(tall)}번 · 하나라도 담음 {rate(tall)} · 실패 없이 끝남 "
              f"{sum(min(r.get('points') or [-1]) >= 0 for r in tall)}   |   낮은 것: {len(low)}번 · 하나라도 담음 {rate(low)}")
        window_report(learned)
        tip = [r for r in learned if r.get("tipped")]
        mism = sum(r.get("cv_matches_truth") is False for r in learned)
        print(f"   작업대 물건을 넘어뜨린 에포크 {len(tip)}개 (그중 다 담음 {sum(bool(r.get('all_loaded')) for r in tip)}) · CV 판정 ≠ 시뮬 정답 {mism}개")
        lying = [r for r in learned if r.get("lying")]                  # 눕힌 배치 (2026-12-02): 안 나오면 PPO 후보 점검, 계속 실패하면 PPO_LYING=off
        if lying:
            moved = [p for r in lying for p in (r.get("parts") or []) if (p.get("moved") or 0) > 0]
            print(f"   눕힌 배치 에포크 {len(lying)}개 · 다 담음 {sum(bool(r.get('all_loaded')) for r in lying)} · 자리 벗어남 {len(moved)}번"
                  + ("   ※ 눕힌 배치가 계속 실패 → PPO_LYING=off 검토" if len(lying) >= 10 and not any(r.get("all_loaded") for r in lying[-10:]) else ""))
        else:
            print("   눕힌 배치 에포크 0개" + ("   ※ 20 에포크 넘게 안 나옴 → PPO_LYING · 빌드 확인" if len(learned) >= 20 else ""))

    print(f"\n== 최근 에포크 {a.last}개")
    print(f"   {'시각':11} {'조합':34} {'끝':16} {'담김':>4} {'점수':>7}  원인")
    for r in mine[-a.last:]:
        mark = "" if r.get("learned") else " (안 셈)"
        print(f"   {r.get('time', '')[5:16]:11} {(r.get('combo') or '-')[:34]:34} {r.get('end', '-')[:16]:16} {r.get('loaded', 0):>4} "
              f"{(r.get('reward') if r.get('reward') is not None else float('nan')):>+7.1f}  {cause_of(r)}{mark}")

    print("\n== 끝난 이유 (시도 전체)")
    for k, n in collections.Counter(cause_of(r) if r.get("learned") else f"안 셈:{r.get('end')}" for r in mine).most_common(10):
        print(f"   {n:4}  {k}")

    ups = [u for u in rows("update_log.jsonl") if a.all or "policy_fail_rate" in u]
    print(f"\n== 정책 갱신 {len(ups)}번 (최근 8)")
    if ups:
        print(f"   {'시각':11} {'에포크':>5} {'정책실패':>8} {'외부실패':>8} {'놓기점수':>8} {'엔트로피':>13} {'가중치':>6} {'가치망오차':>9}")
        for u in ups[-8:]:
            e = u.get("entropy") or [0, 0]
            print(f"   {u.get('time', '')[5:16]:11} {u.get('episodes', 0):>5} {u.get('policy_fail_rate', float('nan')):>8.2f} "
                  f"{u.get('external_fail_rate', float('nan')):>8.2f} {u.get('place_points', float('nan')):>8.2f} "
                  f"{e[0]:>6.2f}→{e[1]:<6.2f} {u.get('entropy_weight', float('nan')):>6.3f} {u.get('value_loss', float('nan')):>9.2f}")
        learning_checks(ups)

    ev = rows("eval_log.jsonl")
    print(f"\n== 평가 (배우지 않음, 같은 조합 · 씨앗)")
    if ev:
        print(f"   {'평가':14} {'번':>3} {'평균점수':>8}  {'담은수/주문수':>12}  {'다 담음/다 담을 수 있는 조합':>26}  {'일부 적재 조합 담은 비율':>22}  끝 코드")
    for label in dict.fromkeys(r.get("eval") for r in ev):
        g = [r for r in ev if r.get("eval") == label]
        done = [r for r in g if "reward" in r]
        full = [r for r in done if not r.get("left")]                     # 계획이 다 넣은 조합
        part = [r for r in done if r.get("left")]                         # 상자에 다 안 들어가는 조합
        ordered = sum(items_of(r) for r in done) or 1
        mean = sum(r["reward"] for r in done) / len(done) if done else float("nan")
        pr = (sum(r.get("loaded", 0) for r in part) / max(1, sum(items_of(r) for r in part))) if part else float("nan")
        ends = " ".join(f"{k}:{n}" for k, n in collections.Counter(r.get("end") for r in g).most_common(3))
        print(f"   {label:14} {len(g):>3} {mean:>+8.1f}  {sum(r.get('loaded', 0) for r in done):>5}/{ordered:<6}  "
              f"{sum(bool(r.get('all_loaded')) for r in full):>12}/{len(full):<13}  {pr:>22.0%}  {ends}")
    if not ev:
        print("   아직 없음")
    pair_report(ev)
    voice = rows("voice_log.jsonl")
    if voice:
        ok = sum(bool(x.get("ok")) for x in voice)
        print(f"\n== 음성 {len(voice)}번 · 조합과 같게 들음 {ok} ({100 * ok // len(voice)}%) · 평균 다시 말하기 "
              f"{sum(len(x.get('tries', [])) for x in voice) / len(voice):.2f}번")
    print(f"\n그림: {RUNS / 'epochs'}/<주문>/plan.png · final.png · compare.png   로그: {RUNS / 'auto_loop.log'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
