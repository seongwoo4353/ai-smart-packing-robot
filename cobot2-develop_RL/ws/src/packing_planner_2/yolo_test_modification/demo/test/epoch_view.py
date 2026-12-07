#!/usr/bin/env python3
"""에포크마다 처음 계획과 실제 결과(CV 격자)를 저장하고 비교한다 (2026-12-01). 로봇 · ROS 없이 동작.

폴더 하나에: plan.json · plan.png (계획), final.json · final.png (상자 위에서 본 5 mm 격자), compare.json · compare.png (비교)
"""
import json
import math
from pathlib import Path

import numpy as np

CELL = 5.0
FULL_MM = 8.0          # 이보다 높으면 그 칸에 물건이 있다고 본다 (가장 낮은 물건 마이쮸 12 mm 보다 낮게)
# 채움 판정 (2026-12-02, 시뮬 120 에포크로 맞춤). 높이만 보면 CV 가 계획보다 평균 216칸 많았다:
#   161칸 = 상자 벽 (가장자리 1칸에 벽 · 테두리 점이 잡힘), 나머지 = 물건 둘레 1칸 (깊이 경계가 번짐).
#   가장자리 1칸을 빼고 3x3 열기(떨어진 작은 조각 지우기)를 하면 칸 수 차이 평균 200 → 42칸 (30 mm 칸으로 약 1.2점), 계획과 겹침 0.74 → 0.91
EDGE_CELLS = 1         # 상자 벽에서 이만큼(칸)은 세지 않음 (계획 · CV 똑같이)
OPEN_CELLS = 1         # 3x3 열기 횟수
# 남는 차이(평균 약 40칸)는 대부분 물건 둘레 1칸 번짐이다. 깎으면(침식) 진짜 칸도 같이 줄어 빼지 않았다 (빠짐 21 → 121칸).


def _shift_all(m, fn):
    p = np.pad(m, 1, constant_values=False)                  # 밖은 빈 칸 (scipy binary_opening 과 같음)
    out = p[1:-1, 1:-1].copy()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            out = fn(out, p[1 + dx:p.shape[0] - 1 + dx, 1 + dy:p.shape[1] - 1 + dy])
    return out


def filled(grid, edge=EDGE_CELLS, opening=OPEN_CELLS):
    """물건이 있는 칸 (불리언). 높이 > FULL_MM, 상자 가장자리 edge 칸 제외, 3x3 열기 opening 번. NaN(못 본 칸) = 빈 칸."""
    m = np.nan_to_num(np.asarray(grid, dtype=float), nan=0.0) > FULL_MM
    if edge:
        m[:edge, :] = m[-edge:, :] = m[:, :edge] = m[:, -edge:] = False
    for _ in range(opening):
        m = _shift_all(m, np.logical_and)
    for _ in range(opening):
        m = _shift_all(m, np.logical_or)
    return m


def plan_grid(items, inner, cell=CELL):
    """계획한 배치의 높이 지도. items: [{"corner": [x, y, z], "size": [dx, dy, dz]}]."""
    g = np.zeros((math.ceil(inner[0] / cell), math.ceil(inner[1] / cell)))
    cx = (np.arange(g.shape[0]) + .5) * cell
    cy = (np.arange(g.shape[1]) + .5) * cell
    for it in items:
        (x, y, z), (dx, dy, dz) = it["corner"], it["size"]
        on = np.outer((cx > x) & (cx < x + dx), (cy > y) & (cy < y + dy))
        g[on] = np.maximum(g[on], z + dz)
    return g


def spot_filled(grid, item, inner, cell=CELL):
    """계획한 자리(바닥 사각형) 칸 중 CV 로 물건이 보이는 칸 비율 (0 ~ 1). 굴러가거나 밀려 자리를 벗어나면 작아진다 (2026-12-02).
    못 본 칸은 빼고 센다. 계획 자리를 하나도 못 보면 None."""
    plan = plan_grid([item], inner, cell) > 0
    seen = plan & ~np.isnan(grid)
    if not seen.any():
        return None
    return round(float((filled(grid) & seen).sum()) / float(seen.sum()), 3)


def cv_grid(data):
    return np.array([[np.nan if v is None else v for v in row] for row in data["height_mm"]], dtype=float)


def compare(plan, actual):
    """격자 전체 비교. seen = 카메라가 본 칸, iou = 물건이 있는 칸의 겹침, floor = 물건이 덮은 칸 수 (J5)."""
    seen = ~np.isnan(actual)
    p, a = filled(plan, opening=0) & seen, filled(actual)
    both, either = int((p & a).sum()), int((p | a).sum())
    diff = np.abs(plan - np.nan_to_num(actual, nan=0.0))[p | a]
    return {"cells": int(plan.size), "seen": int(seen.sum()), "plan_cells": int(filled(plan, opening=0).sum()), "cv_cells": int(a.sum()),
            "iou": round(both / either, 3) if either else None,
            "height_error_mm": round(float(np.median(diff)), 1) if diff.size else None}


def draw(grid, inner, path, title, items=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(7, 5))
    ax = fig.add_subplot(projection="3d")
    if items:
        colors = ["#3b82c4", "#e0913a", "#4fa36b", "#b55fa8", "#c9b23c"]
        for k, it in enumerate(items):
            ax.bar3d(*it["corner"], *it["size"], color=colors[k % 5], alpha=.75, edgecolor="k", linewidth=.3)
    else:
        z = np.nan_to_num(grid, nan=0.0)
        x, y = np.nonzero(z > FULL_MM)
        if len(x):
            ax.bar3d(x * CELL, y * CELL, np.zeros(len(x)), CELL, CELL, z[x, y], color="#3b82c4", shade=True)
        nx, ny = np.nonzero(np.isnan(grid))
        ax.scatter(nx * CELL, ny * CELL, 0, s=1, c="#bbbbbb")                # 회색 = 카메라가 못 본 칸
    ax.set(xlim=(0, inner[0]), ylim=(0, inner[1]), zlim=(0, inner[2]), xlabel="x mm", ylabel="y mm", zlabel="z mm", title=title)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def save_plan(folder, plan):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "plan.json").write_text(json.dumps(plan, ensure_ascii=False, indent=1))
    draw(None, plan["inner"], folder / "plan.png", f"plan {plan['box_id']}", plan["items"])


def save_final(folder, plan, data, loaded):
    """loaded: 실제로 담긴 물건 수. 비교는 담으려고 한 전체 계획과 한다."""
    folder, actual = Path(folder), cv_grid(data)
    grid = plan_grid(plan["items"], plan["inner"])
    if grid.shape != actual.shape:
        raise ValueError(f"격자 크기가 다름 {grid.shape} / {actual.shape}")
    out = {**compare(grid, actual), "loaded": loaded, "planned": len(plan["items"]), "flat": data.get("flat")}
    (folder / "final.json").write_text(json.dumps(data, ensure_ascii=False))
    (folder / "compare.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    draw(actual, plan["inner"], folder / "final.png", "actual (camera)")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(12, 4))
    top = max(1.0, float(grid.max()), float(np.nanmax(actual)) if (~np.isnan(actual)).any() else 1.0)
    for a, g, name in ((ax[0], grid, "plan"), (ax[1], actual, "actual"), (ax[2], actual - grid, "actual - plan")):
        lim = dict(vmin=-top, vmax=top, cmap="coolwarm") if name.endswith("plan") and "-" in name else dict(vmin=0, vmax=top, cmap="viridis")
        fig.colorbar(a.imshow(g.T, origin="lower", **lim), ax=a, label="mm")
        a.set_title(name)
    fig.suptitle(f"IoU {out['iou']}  cells {out['plan_cells']} -> {out['cv_cells']}")
    fig.savefig(folder / "compare.png", dpi=110)
    plt.close(fig)
    return out
