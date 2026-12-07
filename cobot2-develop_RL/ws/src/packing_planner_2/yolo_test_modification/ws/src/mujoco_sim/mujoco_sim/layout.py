"""작업대에 물건을 놓을 자리 (시뮬 · 조합 거르기 공용, 2026-12-02). MuJoCo · ROS 없이 동작.

겹치지 않고, 로봇이 닿고, 관찰 자세에서 다 보이는 자리. 못 찾으면 ValueError.
"""
import math
import random

import numpy as np

CAMERA = (640, 480, 606.0)     # scene.CAMERA 와 같음
TABLE_Z = 0.0345               # scene.TABLE_Z 와 같음
# 물건을 놓는 범위: 로봇이 닿고 관찰 자세에서 다 보이는 곳
AREA_X, AREA_Y, GAP_MM, EDGE_PX = (400, 690), (-290, -30), 15, 20     # GAP 42 -> 15 mm (2026-12-02: 5개짜리도 놓이게)
# 눕히기 멈춤턱 (2026-12-02, B): 멈춤턱 앞면 (x, y) mm, +X 로 밀어 넘어뜨림. 물건은 STATION_ZONE 에 놓지 않음
STATION_STOPPER = (360.0, 10.0)
STATION_ZONE = ((220.0, 610.0), (-50.0, 70.0))


def in_station(x, y):
    (x0, x1), (y0, y1) = STATION_ZONE
    return x0 <= x <= x1 and y0 <= y <= y1


def random_poses(products, items, seed, observe, hand_eye):
    """겹치지 않고, 로봇이 닿고, 관찰 자세에서 다 보이는 자리."""
    from robot_control.transforms import posx_to_matrix
    cam = posx_to_matrix(observe) @ np.array(hand_eye, dtype=float)
    inv, rng = np.linalg.inv(cam), random.Random(seed)
    w, h, f = CAMERA

    def visible(pts):
        c = np.asarray(pts) @ inv[:3, :3].T + inv[:3, 3]
        u, v = f * c[:, 0] / c[:, 2] + w / 2, f * c[:, 1] / c[:, 2] + h / 2
        return c[:, 2].min() > 0 and u.min() > EDGE_PX and v.min() > EDGE_PX and u.max() < w - EDGE_PX and v.max() < h - EDGE_PX
    for _ in range(200):
        out, boxes = [], []
        for pid in sorted((p for p, n in items.items() for _ in range(n)), key=lambda p: -products[p]["length"]):
            s = products[pid]
            for _ in range(300):
                x, y, yaw = rng.uniform(*AREA_X), rng.uniform(*AREA_Y), rng.uniform(60, 120) if s["length"] > 200 else rng.uniform(0, 180)
                c, si = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                hx, hy = s["length"] / 2, s["width"] / 2
                xy = [(x + c * a * hx - si * b * hy, y + si * a * hx + c * b * hy) for a in (-1, 1) for b in (-1, 1)]
                lo, hi = np.min(xy, axis=0), np.max(xy, axis=0)
                top = [(*p, TABLE_Z * 1000 + s["height"]) for p in xy]
                if not (240 < math.hypot(x, y) < 690) or lo[1] < -315 or not visible(top + [(*p, TABLE_Z * 1000) for p in xy]):
                    continue
                (zx0, zx1), (zy0, zy1) = STATION_ZONE
                if lo[0] < zx1 and hi[0] > zx0 and lo[1] < zy1 and hi[1] > zy0:      # 눕히기 자리 비움
                    continue
                if any(lo[0] < b[2] + GAP_MM and hi[0] > b[0] - GAP_MM and lo[1] < b[3] + GAP_MM and hi[1] > b[1] - GAP_MM for b in boxes):
                    continue
                boxes.append((*lo, *hi))
                out.append((pid, round(x, 1), round(y, 1), round(yaw, 1)))
                break
            else:
                break
        if len(out) == sum(items.values()):
            return out
    raise ValueError("물건을 다 보이게 놓을 자리가 없습니다 (개수를 줄이세요)")
