"""형태 값: 제품을 등록할 때 한 번 계산해 DB(물성 딕셔너리)에 넣는다 (2026-11-30 사용자 결정).

형태가 늘어나도 계획 코드는 그대로: 형태마다 다른 것은 '꼭짓점 만드는 함수' 하나뿐이고,
나머지(부피 · 무게중심 · 놓일 수 있는 자세 · 자세별 바닥/윗면 넓이 · 감싸는 상자 · 구름)는 볼록 껍질 하나로 같은 방식으로 계산한다.

  놓일 수 있는 자세 = 볼록 껍질의 면(같은 평면 삼각형 묶음) 중, 그 면을 바닥에 댔을 때 무게중심이 면 안에 떨어지는 것
                      (Wiegley 외 1996 의 '정지 자세' 계산과 같은 생각)
  자세별 값
    aabb_mm        : 바닥 넓이가 가장 작게 수평 회전했을 때 감싸는 상자 [긴 변, 짧은 변, 높이]
    footprint_mm2  : 바닥에 닿는 면 넓이 (누운 원통 · 원뿔대처럼 선으로 닿으면 ≈ 0 → rolls)
    top_mm2        : 맨 위 평평한 면 넓이 (위에 올릴 때 받침, 0 이면 위 적재 불가)
    support_ratio  : top_mm2 / (aabb 바닥)  ← 지금 코드의 FILL_FACTOR(원통 0.785 · 육각 0.866)를 대신함
    com_z_mm       : 바닥에서 무게중심 높이 (밀도 균일 가정)
    margin_mm      : 무게중심 투영과 바닥 면 가장자리 거리 (작을수록 넘어지기 쉬움)

  python3 -m fastpack.geometry                    # 계산 결과 보기
  python3 -m fastpack.geometry --write data/ontology_dict.json   # 각 제품에 geom 필드를 넣음 (원본 키는 그대로)

원 · 원뿔대는 다각형으로 근사: 값 계산 256 각 (부피 오차 0.01 %), 저장하는 껍질 꼭짓점 32 각 (충돌 검사용).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull

EPS_PLANE = 1e-3    # mm, 같은 평면으로 보는 거리 (다각형 근사의 옆 꼭짓점은 빼야 함)
LINE_MM = 2.0       # mm, 바닥 면 짧은 폭이 이보다 좁으면 선 접촉 (구름)


# ------------------------------------------------------------------ 형태 → 꼭짓점 (형태마다 다른 부분은 여기뿐)
def _ring(radius: float, z: float, n: int, phase: float = 0.0):
    return [(radius * math.cos(phase + 2 * math.pi * k / n), radius * math.sin(phase + 2 * math.pi * k / n), z)
            for k in range(n)]


def vertices(shape: str, p: dict, n: int = 256) -> np.ndarray:
    """로컬 좌표: 바닥 중심 원점, z = 기둥 축 (작업대에 세운 자세)."""
    if shape == "box":
        L, W, H = p["L"], p["W"], p["H"]
        return np.array([(x, y, z) for x in (-L / 2, L / 2) for y in (-W / 2, W / 2) for z in (0, H)], float)
    if shape == "cylinder":
        r, h = p["d"] / 2, p["h"]
        return np.array(_ring(r, 0, n) + _ring(r, h, n), float)
    if shape == "hex_prism":
        rc = p["corner"] / 2                                       # 외접원 반지름 = 대각 / 2
        return np.array(_ring(rc, 0, 6, math.pi / 6) + _ring(rc, p["h"], 6, math.pi / 6), float)
    if shape == "frustum":                                         # 원뿔대: 아래 지름 d0, 위 지름 d1
        return np.array(_ring(p["d0"] / 2, 0, n) + _ring(p["d1"] / 2, p["h"], n), float)
    raise ValueError(f"모르는 형태 {shape}: vertices() 에 꼭짓점 함수를 추가하세요")


def params_from_prop(prop: dict) -> tuple[str, dict]:
    """물성 딕셔너리 한 항목 → (형태, 형태 값). params 가 있으면 그대로, 없으면 지금 size 규칙에서 읽음."""
    shape = prop.get("shape", "box")
    if "params" in prop:
        return shape, dict(prop["params"])
    s = [float(v) for v in prop["size"]]
    if shape == "box":
        L, W, H = sorted(s, reverse=True)
        return shape, {"L": L, "W": W, "H": H}
    if shape == "cylinder":                                        # size = [높이, 지름, 지름]
        return shape, {"h": s[0], "d": s[1]}
    if shape == "hex_prism":                                       # size = [높이, 대각, 대각], grip_width = 맞변
        return shape, {"h": s[0], "corner": s[1]}
    raise ValueError(f"{shape}: params 를 넣어 주세요")


# ------------------------------------------------------------------ 볼록 껍질 하나로 공통 계산
def _area2(pts: np.ndarray) -> float:
    if len(pts) < 3:
        return 0.0
    try:
        return float(ConvexHull(pts).volume)                       # 2 차원에서 volume = 넓이
    except Exception:
        return 0.0                                                 # 한 줄 위 (선 접촉)


def _centroid(V: np.ndarray, hull: ConvexHull) -> np.ndarray:
    o = V.mean(axis=0)
    tot, c = 0.0, np.zeros(3)
    for s in hull.simplices:
        a, b, d = V[s]
        v = abs(np.dot(a - o, np.cross(b - o, d - o))) / 6
        tot += v
        c += v * (o + a + b + d) / 4
    return c / tot


def _rot_to_down(nrm: np.ndarray) -> np.ndarray:
    """바깥 법선 nrm 을 (0, 0, −1) 로 보내는 회전."""
    a, b = nrm / np.linalg.norm(nrm), np.array([0.0, 0.0, -1.0])
    v, c = np.cross(a, b), float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 / (1 + c))


def _min_aabb_yaw(P2: np.ndarray) -> tuple[float, float, float]:
    """수평 회전 중 감싸는 직사각형 넓이 최소 (볼록 다각형은 한 변과 나란한 방향에서 최소)."""
    h = ConvexHull(P2)
    best = None
    pts = P2[h.vertices]
    for k in range(len(pts)):
        e = pts[(k + 1) % len(pts)] - pts[k]
        th = math.atan2(e[1], e[0])
        R = np.array([[math.cos(-th), -math.sin(-th)], [math.sin(-th), math.cos(-th)]])
        q = pts @ R.T
        w, d = q[:, 0].ptp(), q[:, 1].ptp()
        if best is None or w * d < best[0] - 1e-6:
            best = (w * d, max(w, d), min(w, d))
    return best[1], best[2], best[0]


def compute(shape: str, p: dict) -> dict:
    V = vertices(shape, p)
    hull = ConvexHull(V)
    com = _centroid(V, hull)
    faces: dict[tuple, np.ndarray] = {}
    for eq in hull.equations:                                      # 같은 평면 삼각형 묶기
        key = tuple(np.round(eq, 3))
        faces.setdefault(key, eq)
    poses, seen = [], []
    for eq in faces.values():
        nrm, off = eq[:3], eq[3]
        on = V[np.abs(V @ nrm + off) < EPS_PLANE]
        R = _rot_to_down(nrm)
        W_ = V @ R.T
        z0 = W_[:, 2].min()
        W_[:, 2] -= z0
        c = R @ com
        c[2] -= z0
        base = (on @ R.T)[:, :2]
        a_base = _area2(base)
        line = a_base <= 1.0 or _min_aabb_yaw(base)[1] < LINE_MM     # 다각형 근사의 가는 띠 = 선 접촉
        # 무게중심 투영이 바닥 면 안인가 (선 접촉이면 그 선분 위, 여유 1 mm)
        if not line:
            hb = ConvexHull(base)
            d = -(hb.equations[:, :2] @ c[:2] + hb.equations[:, 2])
            margin = float(d.min())
            if margin < -1.0:
                continue
        else:
            margin = 0.0
            seg = base - base.mean(axis=0)
            u = np.linalg.svd(seg)[2][0]
            t = (base @ u)
            if not (t.min() - 1.0 <= c[:2] @ u <= t.max() + 1.0) or abs(np.cross(np.append(u, 0), np.append(c[:2] - base.mean(0), 0))[2]) > 1.0:
                continue
        top = W_[W_[:, 2] > W_[:, 2].max() - EPS_PLANE][:, :2]
        a_top = _area2(top)
        if a_top > 1.0 and _min_aabb_yaw(top)[1] < LINE_MM:
            a_top = 0.0                                            # 윗면도 가는 띠면 평평한 면이 아님
        if line:
            a_base = 0.0
        L, Wd, foot_aabb = _min_aabb_yaw(W_[:, :2])
        H = float(W_[:, 2].max())
        sig = (L, Wd, H, a_base, a_top)
        if any(all(abs(x - y) <= max(1.0, 0.01 * abs(y)) for x, y in zip(sig, o)) for o in seen):
            continue                                               # 대칭으로 같은 자세 (허용 오차 1 mm · 1 %)
        seen.append(sig)
        poses.append({"up": [round(float(v), 4) for v in (R.T @ np.array([0, 0, 1.0]))],
                      "aabb_mm": [round(L, 1), round(Wd, 1), round(H, 1)],
                      "footprint_mm2": round(a_base), "top_mm2": round(a_top),
                      "support_ratio": round(a_top / foot_aabb, 3), "com_z_mm": round(float(c[2]), 1),
                      "margin_mm": round(margin, 1), "rolls": bool(line)})
    poses.sort(key=lambda q: (q["rolls"], -q["footprint_mm2"], q["aabb_mm"][2]))
    Vs = vertices(shape, p, n=32)
    hs = ConvexHull(Vs)
    return {"shape": shape, "params": p, "volume_mm3": round(float(hull.volume)),
            "com_mm": [round(float(v), 1) for v in com],
            "hull_mm": [[round(float(x), 1) for x in Vs[i]] for i in hs.vertices], "poses": poses,
            "_how": "fastpack.geometry.compute (볼록 껍질), 손으로 고치지 말 것"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", default="", help="물성 딕셔너리 JSON 에 geom 필드를 넣어 저장")
    ap.add_argument("--file", default=str(Path(__file__).resolve().parent.parent / "data" / "ontology_dict.json"))
    a = ap.parse_args()
    path = Path(a.write or a.file)
    d = json.loads(path.read_text(encoding="utf-8"))
    for k, prop in d.items():
        if k.startswith("_"):
            continue
        g = compute(*params_from_prop(prop))
        prop["geom"] = g
        ps = " | ".join(f"{q['aabb_mm']} 바닥 {q['footprint_mm2']} 위 {q['top_mm2']}{' 구름' if q['rolls'] else ''}"
                        for q in g["poses"])
        print(f"{k:18s} {g['shape']:9s} 부피 {g['volume_mm3']/1e3:8.1f} cm³  자세 {len(g['poses'])}: {ps}")
    if a.write:
        path.write_text(json.dumps(d, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        print(f"저장: {path}")


if __name__ == "__main__":
    main()
