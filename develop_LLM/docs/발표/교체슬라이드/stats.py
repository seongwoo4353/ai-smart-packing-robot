"""교체 슬라이드 수치: 원자료에서 다시 계산하고 설계 문서 값과 같은지 확인한다."""
import json
import math
import os
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.normpath(os.path.join(HERE, "..", ".."))
EVAL_JSON = os.path.join(DOCS, "2026-12-03-LLM복구-gpt4o-평가.json")

# ───────────── 통계 ─────────────
def wilson(k, n, z=1.96):
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return c - h, c + h


def mcnemar_exact(b, c):
    n, k = b + c, min(b, c)
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)


def paired_diff_ci(b, c, n, z=1.96):
    """짝 비교 성공률 차이 (c − b) / n 과 95% 구간 (나빠진 b, 좋아진 c)."""
    d = (c - b) / n
    se = math.sqrt(b + c - (c - b) ** 2 / n) / n
    return d, d - z * se, d + z * se


def llm_eval():
    d = json.load(open(EVAL_JSON, encoding="utf-8"))
    rule = llm = only_rule = only_llm = runs = bad = 0
    lat, bad_ids = [], set()
    for cs in d["cases"]:
        rg = cs["rule"]["grade"] == "good"
        g = [r["grade"] for r in cs["runs"]]
        lg = Counter(g)["good"] * 2 > len(g)          # 3번 중 다수결
        rule += rg
        llm += lg
        only_rule += rg and not lg
        only_llm += lg and not rg
        for r in cs["runs"]:
            runs += 1
            if r["grade"] == "bad":
                bad += 1
                bad_ids.add(cs["id"])
            if r["by"] == "llm":
                lat.append(r["latency_s"])
    lat.sort()
    st = d["stress"]
    return dict(n=len(d["cases"]), rule=rule, llm=llm, only_rule=only_rule, only_llm=only_llm,
                runs=runs, bad=bad, bad_ids=sorted(bad_ids),
                lat_med=lat[len(lat) // 2], lat_p90=lat[int(0.9 * len(lat))], lat_max=lat[-1],
                stress_ok=sum(s["is_safe_default"] for s in st), stress_n=len(st))


E = llm_eval()
# 설계 문서와 같은 값인지 확인 (원자료가 바뀌면 여기서 멈춤)
assert (E["n"], E["rule"], E["llm"], E["only_rule"], E["only_llm"]) == (24, 15, 12, 5, 2), E
assert (E["runs"], E["bad"], E["bad_ids"]) == (70, 3, ["J2"]), E
assert (E["stress_ok"], E["stress_n"]) == (24, 24), E
P_LLM = mcnemar_exact(E["only_rule"], E["only_llm"])
RL_RULE, RL_RES, RL_N, RL_WORSE, RL_BETTER = 272, 283, 300, 1, 12
P_RL = mcnemar_exact(RL_WORSE, RL_BETTER)
RL_D = paired_diff_ci(RL_WORSE, RL_BETTER, RL_N)
assert abs(P_RL - 0.0034) < 1e-4 and abs(P_LLM - 0.453) < 1e-3


def pct(x, nd=1):
    return f"{100 * x:.{nd}f}"


