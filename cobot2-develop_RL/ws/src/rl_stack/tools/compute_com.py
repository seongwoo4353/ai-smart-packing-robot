#!/usr/bin/env python3
"""물품별 무게중심 · 관성 계산 → assets/product_com.json (sim/scene.py 가 읽어 물품 body 에 직접 넣음).

가정: 내용물이 고르게 찬 단단한 물체 (밀도 균일). 실제 쏠림을 알면 json 의 com_m 만 고치면 됨.
  상자(P002 · P003 · P005) · 원기둥(P004): 공식
  육각기둥(P006) · 원뿔대(P007): 메시(팀원 obj, m 단위) 부피 적분 (trimesh)
좌표: 물품 body 기준 (원점 = 둘레 상자 중심, z 위). 단위 m, kg, kg·m².
질량은 scene.MASS_KG (DB 무게). 학습 중 무게 무작위화는 관성도 같은 비율로 바꿈 (grasp_env).

실행: cd rl_stack && env -u PYTHONPATH ~/rl_venv/bin/python -m tools.compute_com
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import trimesh

from sim.scene import ASSETS, CYLINDERS, GRASP_PRODUCTS, MASS_KG, MESH_ITEMS, load_products, size_m

OUT = Path(__file__).resolve().parents[1] / "assets/product_com.json"


def box(m, l, w, h):
    return np.zeros(3), np.diag([m * (w * w + h * h) / 12, m * (l * l + h * h) / 12, m * (l * l + w * w) / 12])


def cylinder(m, r, h):
    i_side = m * (3 * r * r + h * h) / 12
    return np.zeros(3), np.diag([i_side, i_side, m * r * r / 2])


def mesh(m, name):
    tm = trimesh.load(ASSETS / f"{name}.obj", force="mesh")
    if not tm.is_watertight:
        raise ValueError(f"{name}: 닫힌 메시가 아님 → 부피 계산 불가")
    tm.density = m / tm.volume
    return np.array(tm.center_mass), np.array(tm.moment_inertia)   # 무게중심 기준 관성


def main():
    products = load_products()
    out = {}
    print(f"{'물품':5s} {'모양':8s} {'질량(g)':>7s}  무게중심 (x, y, z mm, 둘레 상자 중심 기준)")
    for pid in GRASP_PRODUCTS:
        m = MASS_KG[pid]
        l, w, h = size_m(products[pid])
        if pid in MESH_ITEMS:
            com, inertia = mesh(m, MESH_ITEMS[pid])
            shape = "메시"
        elif pid in CYLINDERS:
            com, inertia = cylinder(m, w / 2, h)
            shape = "원기둥"
        else:
            com, inertia = box(m, l, w, h)
            shape = "상자"
        com = np.where(np.abs(com) < 1e-9, 0.0, com)
        out[pid] = dict(com_m=[float(v) for v in com], mass_kg=m,
                        fullinertia=[float(inertia[0, 0]), float(inertia[1, 1]), float(inertia[2, 2]),
                                     float(inertia[0, 1]), float(inertia[0, 2]), float(inertia[1, 2])],
                        shape=shape, height_m=h)
        print(f"{pid:5s} {shape:8s} {m*1000:7.0f}  ({com[0]*1000:+6.2f}, {com[1]*1000:+6.2f}, {com[2]*1000:+6.2f})"
              f"  → 바닥에서 {(h / 2 + com[2]) * 1000:5.1f}mm (높이 {h*1000:.0f}mm 의 {(0.5 + com[2] / h)*100:.0f}%)")
    out["_note"] = ("compute_com.py: 밀도 균일 가정. com_m = 물품 body(둘레 상자 중심) 기준 무게중심. "
                    "fullinertia = 무게중심 기준 [ixx, iyy, izz, ixy, ixz, iyz]")
    OUT.write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(f"\n저장: {OUT}")


if __name__ == "__main__":
    main()
