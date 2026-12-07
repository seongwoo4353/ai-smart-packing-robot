"""① 하한: 걸리면 '어떤 배치로도' 그 상자에 다 안 들어감 → 탐색 없이 버려도 답을 놓치지 않는다 (§10.3).

모두 필요조건이라 건전(sound)하다: 들어가는 상자를 잘못 버리는 일은 없다. 대신 못 거르는 경우는 있다.
측정 (2026-11-30, 26 장면): B0 · B1 이 대부분을 거르고, 나머지는 조건(포장 규칙) 때문에 안 되는 경우라 탐색이 맡는다.

물건 i 의 허용 자세 O_i (이 상자에 들어가는 것만), 자세 o 의 수평 두 길이 · 높이 (a_o, b_o, h_o).
상자 안쪽 L = 긴 변 − 2 tol, W = 짧은 변 − 2 tol, H = 높이 − 높이 여유.
"""
from __future__ import annotations

from core.bin_packing import COLD_TEMPS, Box, Item, PackingConfig

from .common import oris, usable

EPS = 1e-6


def _fit_oris(it: Item, L: float, W: float, H: float, pcfg: PackingConfig):
    """이 상자에 들어가는 (a, b, h): a 는 긴 변(L) 방향, b 는 짧은 변(W) 방향 길이."""
    out = []
    for ax in oris(it, pcfg):
        a, b, h = (it.dims_mm[ax[0]], it.dims_mm[ax[1]], it.dims_mm[ax[2]])
        if a <= L + EPS and b <= W + EPS and h <= H + EPS:
            out.append((a, b, h))
    return out


def _layers(heights: list[float], H: float) -> int:
    """한 수직선 위에 겹칠 수 있는 물건 수 상한: 낮은 것부터 쌓아 H 를 넘기 직전 개수 (n_t)."""
    n, s = 0, 0.0
    for h in sorted(heights):
        if s + h > H + EPS:
            break
        s, n = s + h, n + 1
    return max(n, 1)


def reject_reasons(items: list[Item], box: Box, pcfg: PackingConfig, rules: dict | None = None) -> list[str]:
    """빈 목록이면 하한으로는 못 거름 (들어갈 수도 있음). 무엇이든 있으면 확실히 안 들어감."""
    rules = rules or {}
    L, W, H = usable(box, pcfg)
    items = [it for it in items if not it.is_icepack] + [it for it in items if it.is_icepack]
    fit = {it.instance_id: _fit_oris(it, L, W, H, pcfg) for it in items}

    # B0 치수: 어떤 자세로도 안 들어가는 물건
    bad = [k for k, v in fit.items() if not v]
    if bad:
        return [f"B0 치수: {', '.join(bad)} 이 어떤 자세로도 안 들어감"]
    why: list[str] = []

    # B1 부피 (상자형 근사 부피 = 감싸는 상자. plan-agents 와 같은 기준)
    vol = sum(it.volume for it in items)
    if vol > L * W * H + EPS:
        why.append(f"B1 부피: {vol/1e6:.2f} L > {L*W*H/1e6:.2f} L")

    hmin = {k: min(o[2] for o in v) for k, v in fit.items()}
    amin = {k: min(o[0] * o[1] for o in v) for k, v in fit.items()}

    # B2 바닥 × 층: Σ 최소 바닥 넓이 ≤ L W n_t
    n_t = _layers(list(hmin.values()), H)
    if sum(amin.values()) > L * W * n_t + EPS:
        why.append(f"B2 바닥×층: 바닥 넓이 합 > 상자 바닥 × {n_t}층")

    # B3 가운데 기둥: 모든 자세 · 회전에서 a > L/2 이고 b > W/2 → 상자 가운데 수직선을 반드시 지남 → 높이 합 ≤ H
    def covers_center(v):
        rot = [(a, b) for a, b, _ in v] + [(b, a) for a, b, _ in v if b <= L + EPS and a <= W + EPS]
        return all(a > L / 2 + EPS and b > W / 2 + EPS for a, b in rot)
    big = [k for k, v in fit.items() if covers_center(v)]
    if sum(hmin[k] for k in big) > H + EPS:
        why.append(f"B3 가운데 기둥: {len(big)}개 높이 합 > {H:.0f}")

    # B4 가운데 단면: 어느 자세로도 한 축 길이가 그 축 절반을 넘으면 그 단면(다른 수평 길이 × H)을 나눠 씀
    for axis_len, other_len, name in ((L, W, "x"), (W, L, "y")):
        tot = 0.0
        for v in fit.values():
            cs = []
            for a, b, h in v:
                for p, q in ((a, b), (b, a)):
                    lim_p, lim_q = (L, W) if axis_len == L else (W, L)
                    if p <= lim_p + EPS and q <= lim_q + EPS:
                        cs.append((p > axis_len / 2 + EPS, q * h))
            if cs and all(c for c, _ in cs):
                tot += min(x for _, x in cs)
        if tot > other_len * H + EPS:
            why.append(f"B4 가운데 단면 {name}: 단면 넓이 합 > {other_len:.0f}×{H:.0f}")

    # R2 차가운 것 아래: 차가운 물건은 바닥이나 차가운 물건 위에만 → 차가운 물건끼리 쌓을 수 있는 층 수 안에
    if rules.get("cold_bottom"):
        cold = [it.instance_id for it in items if it.temperature in COLD_TEMPS and not it.is_icepack]
        if cold:
            n_c = _layers([hmin[k] for k in cold], H)
            if sum(amin[k] for k in cold) > L * W * n_c + EPS:
                why.append("R2 차가운 것 아래: 차가운 물건 바닥 넓이 합 > 상자 바닥 × 차가운 층 수")
    # (위 금지 물건은 그 아래에 다른 물건이 올 수 있어서 '기둥을 혼자 쓴다'는 하한은 건전하지 않음 → 넣지 않음)
    return why
