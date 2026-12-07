"""CPU packing environment built on the existing planner's placement contracts."""
from dataclasses import replace
from functools import lru_cache
from itertools import combinations, product
from math import ceil, cos, floor, gcd, hypot, pi, prod, sin, sqrt
from time import monotonic

import numpy as np
from shapely.geometry import Point, Polygon, box as rectangle
from shapely.ops import unary_union

from . import phase2_reward as points
from .bin_packing import (EPS, TOUCH_MM, Placement, candidate_positions,
                          check_placement, orientations)

SHAPES = ("box", "cylinder", "hex_prism")
WEIGHTS = (0.30, 0.20, 0.10, 0.40)
REWARD_CELL_MM = 5
INVALID_PENALTY = -0.1
MAX_CONSECUTIVE_INVALID = 10
CENTER_REWARD, CENTER_LIMIT = 0.02, 0.3     # 중심 보상: 5 mm 한 칸당 점수, 한도 (담김 · 바닥 점수를 넘지 않게)
FLOOR_GAIN, FLOOR_SHORT, J4_LIMIT = 2.0, -1.0, 0.5   # 목적함수 개선 보상 (improvement)


def center(p):
    return tuple(x + d / 2 for x, d in zip(p.pos_mm, p.size_mm))


def lying(p) -> bool:
    """상자 안에서 누운 자세: 눕힌 배치(axes[2] != 2) 또는 작업대에 누운 물건을 그대로 놓음 (2026-12-03)."""
    return p.axes[2] != 2 or p.item.table_lying


@lru_cache(maxsize=4096)
def footprint(p):
    x, y, _ = center(p)
    a, b = (d / 2 for d in p.size_mm[:2])
    if p.item.shape == "box" or lying(p):                 # 눕힌 기둥은 위에서 보면 직사각형 (2026-12-02)
        return rectangle(x-a, y-b, x+a, y+b)
    if p.item.shape == "cylinder":
        return Polygon([(x+a*cos(i*pi/48), y+b*sin(i*pi/48)) for i in range(96)])
    # Regular-hex template scaled to the measured XY extents.
    if p.axes == (1, 0, 2):
        return Polygon([(x+a*sin(i*pi/3)*2/sqrt(3), y+b*cos(i*pi/3)) for i in range(6)])
    return Polygon([(x+a*cos(i*pi/3), y+b*sin(i*pi/3)*2/sqrt(3)) for i in range(6)])


@lru_cache(maxsize=4096)
def _vertices(p):
    return np.asarray(footprint(p).exterior.coords[:-1])


def _support(p, direction):
    if p.item.shape == "cylinder" and not lying(p):
        radii = np.asarray(p.size_mm[:2]) / 2
        scaled = radii * direction
        return np.asarray(center(p)[:2]) + radii * scaled / np.linalg.norm(scaled)
    vertices = _vertices(p)
    return vertices[np.argmax(vertices @ direction)]


def gjk_xy(a, b):
    """Distance between convex XY footprints using the GJK distance iteration."""
    point = np.array([1.0, 0.0])
    simplex = []
    previous = float("inf")
    for _ in range(96):
        support = _support(a, -point) - _support(b, point)
        if simplex and point @ (point - support) <= 1e-9:
            return float(np.linalg.norm(point))
        simplex.append(support)
        if len(simplex) == 3:
            signs = [float(u[0]*v[1] - u[1]*v[0]) for u, v in
                     zip(simplex, simplex[1:] + simplex[:1])]
            if min(signs) >= 0 or max(signs) <= 0:
                if max(signs) - min(signs) > 1e-12 or any(abs(s) > 1e-12 for s in signs):
                    return 0.0
        nearest = [(float(v @ v), v, [v]) for v in simplex]
        for u, v in combinations(simplex, 2):
            edge = v - u
            length = edge @ edge
            if length > 1e-18:
                t = -float(u @ edge) / length
                if 0 < t < 1:
                    q = u + t * edge
                    nearest.append((float(q @ q), q, [u, v]))
        squared, point, simplex = min(nearest, key=lambda entry: entry[0])
        if squared < 1e-16:
            return 0.0
        if abs(previous - squared) <= 1e-12 * max(1., squared):
            return sqrt(squared)
        previous = squared
    return float(footprint(a).distance(footprint(b)))


def surface_gap(a, b):
    return hypot(gjk_xy(a, b), max(0., a.pos_mm[2]-b.top, b.pos_mm[2]-a.top))


def envelope_extents(placed):
    if not placed:
        return (0., 0., 0.)
    return tuple(max(p.hi(axis) for p in placed) -
                 min(p.pos_mm[axis] for p in placed) for axis in range(3))


def envelope_cells(placed):
    """Count 5 mm cells spanning the enclosing box, including partial cells."""
    return prod(ceil(max(0., extent - EPS) / REWARD_CELL_MM)
                for extent in envelope_extents(placed))


def objectives(placed):
    if not placed:
        return (0., 0., 0., 0.)
    centers = np.array([center(p) for p in placed])
    pairs = list(combinations(range(len(placed)), 2))
    j1 = sum(np.linalg.norm(centers[i]-centers[j]) for i, j in pairs) / max(1, len(pairs))
    j2 = np.mean(np.sum((centers-centers.mean(axis=0))**2, axis=1))
    j3 = sum(surface_gap(placed[i], placed[j]) for i, j in pairs) / max(1, len(pairs))
    return tuple(map(float, (j1, j2, j3, prod(envelope_extents(placed)))))


def cost(placed, box, metrics=None):
    d = sqrt(sum(x*x for x in box.inner_mm))
    return float(np.dot(WEIGHTS, np.asarray(objectives(placed) if metrics is None else metrics) / [d, d*d, d, box.volume]))


def floor_cells(placed):
    """J5: 상자 맨 밑을 채운 5 mm 칸 수 (바닥에 닿은 물건의 바닥 면적 / 25 mm²)."""
    return round(sum(footprint(p).area for p in placed if p.pos_mm[2] < EPS) / REWARD_CELL_MM**2)


def floor_distance(placed):
    """바닥에 놓인 물건끼리 중심의 XY 평균 거리 (mm). 높이는 빼고, 2개 미만이면 0."""
    xy = np.array([center(p)[:2] for p in placed if p.pos_mm[2] < EPS])
    if len(xy) < 2:
        return 0.
    return float(np.mean([np.linalg.norm(a-b) for a, b in combinations(xy, 2)]))


def max_floor_cells(items, box):
    """채울 수 있는 최대 칸 = min(바닥 전체, 물건 바닥 면적의 합)."""
    floor_area = box.inner_mm[0] * box.inner_mm[1]
    area = sum(i.dims_mm[0] * i.dims_mm[1] for i in items)
    return max(1, round(min(floor_area, area) / REWARD_CELL_MM**2))


def floor_j4(placed, box):
    """팀 결정 (2026-12-01): ① 바닥을 최대한 채우고 ② 그중 J4(감싸는 부피)가 가장 작은 배치. 작을수록 좋다."""
    return (-floor_cells(placed), prod(envelope_extents(placed)) / box.volume)


def improvement(placed, baseline, box, objective="floor_j4"):
    """목적함수가 기준 배치(baseline)보다 얼마나 나아졌는지. 다 담은 배치끼리만 비교한다. 같으면 0, 나으면 +, 나쁘면 −.

    floor_j4: ① 바닥 칸이 기준보다 적으면 −1 보다 작은 값 (② 로 메울 수 없음)
              ② 바닥 칸이 같거나 많으면 바닥 증가 + J4 감소율 + XY 중심 거리 감소 (합이 −0.8 보다 작아지지 않음)
    j1234:    가중합 목적함수의 감소율"""
    if objective != "floor_j4":
        before = cost(baseline, box)
        return float(np.clip((before-cost(placed, box))/max(before, 1e-6), -1., 1.))
    most = max_floor_cells([p.item for p in placed], box)
    gain = (floor_cells(placed)-floor_cells(baseline))/most
    if gain < 0:
        return FLOOR_SHORT + FLOOR_GAIN*gain
    j4 = prod(envelope_extents(baseline))
    smaller = float(np.clip((j4-prod(envelope_extents(placed)))/max(j4, 1e-6), -J4_LIMIT, J4_LIMIT))
    nearer = float(np.clip(CENTER_REWARD*(floor_distance(baseline)-floor_distance(placed))/REWARD_CELL_MM,
                           -CENTER_LIMIT, CENTER_LIMIT))
    return FLOOR_GAIN*gain + smaller + nearer


def occupied_volume(p):
    area = p.size_mm[0]*p.size_mm[1]*pi/4 if p.item.shape == "cylinder" and not lying(p) else footprint(p).area
    return area*p.size_mm[2]


def _contacts(p, prefix):
    outline = footprint(p)
    return [(i, outline.intersection(footprint(other))) for i, other in enumerate(prefix)
            if abs(other.top-p.pos_mm[2]) <= TOUCH_MM]


def dependencies(placed):
    return {p.item.instance_id: [placed[j].item.instance_id for j, area in
            _contacts(p, placed[:i]) if area.area > EPS] for i, p in enumerate(placed)}


def stable(placed, min_support):
    masses = [p.item.weight_g if p.item.weight_g > 0 else 1.0 for p in placed]
    # Existing motion contract maps local axes into box axes. Yaw 90 reverses local Y.
    loads = [np.asarray(center(p)[:2]) + np.array([
        p.item.com_offset_mm[p.axes[0]] * (-1 if p.yaw_in_box_deg == 90 else 1),
        p.item.com_offset_mm[p.axes[1]]]) for p in placed]
    moments = [xy*mass for xy, mass in zip(loads, masses)]
    for i in reversed(range(len(placed))):
        p = placed[i]
        if p.pos_mm[2] < EPS:
            if not footprint(p).covers(Point(moments[i]/masses[i])):
                return False
            continue
        contacts = [(j, area) for j, area in _contacts(p, placed[:i]) if area.area > EPS]
        support = unary_union([area for _, area in contacts])
        if support.area < min_support*footprint(p).area or not support.convex_hull.covers(
                Point(moments[i]/masses[i])):
            return False
        for j, area in contacts:
            fraction = area.area/sum(region.area for _, region in contacts)
            masses[j] += fraction*masses[i]
            moments[j] += fraction*moments[i]
    return True


class PlanTimeout(ValueError):
    """정한 시간 안에 배치를 못 찾음."""


def spread(positions, limit):
    """앞에서부터 limit 개만 남기면 상자 한쪽에 몰린다 → 닿는 자리(앞쪽)는 limit 의 절반까지 먼저, 나머지는 상자 전체에서 고르게 (2026-12-01)."""
    rows = list(positions)
    head, tail = rows[:limit//2], rows[limit//2:]
    if not tail:
        return head
    step = next(k for k in range(max(1, int(len(tail)*.618)), 2*len(tail)+2) if gcd(k, len(tail)) == 1)
    return head + [tail[(k*step) % len(tail)] for k in range(len(tail))]


class PackingEnv:
    """Candidates grouped by item provide both action masks without padding."""

    objective = "j1234"        # "floor_j4": ① 바닥(J5) ② J4
    floor_first = False        # 바닥에 놓을 수 있는 동안은 바닥 자리만 고른다

    def __init__(self, items, box, grip, config, grid_mm=10, limit=32, accept=None):
        if grid_mm not in (5, 10) or limit < 1:
            raise ValueError("grid_mm must be 5 or 10 and limit must be positive")
        self.remaining = list(items)
        self.placed = []
        self.box, self.grip, self.config = box, grip, config
        self.grid_mm, self.limit, self.accept = grid_mm, limit, accept
        self.previous_cost = 0.0
        self.previous_envelope_cells = 0
        self.previous_center_distance = 0.0
        self.invalid_streak = 0
        self.invalid_actions = 0
        self.total_reward = 0.0
        self.real_scale = False         # True: 실제 로봇 학습용. 칸 · 중심 보상을 0 ~ 1 크기로 (로봇 결과 보상이 묻히지 않게, 2026-12-01)
        self.trace = []                 # 선택마다 점수 내역 (rollout 의 history 와 같은 순서)
        self.baseline = None            # 목적함수 개선 보상의 기준 배치. None 이면 개선 보상 없음
        self.deadline = None            # time.monotonic() 기준. 넘으면 PlanTimeout
        self._cache = {}

    def _floor_terms(self):
        items = [p.item for p in self.placed] + self.remaining
        return (floor_cells(self.placed) / max_floor_cells(items, self.box),
                prod(envelope_extents(self.placed)) / self.box.volume, floor_cells(self.placed))

    def score(self, placed):
        """center_offset 이 줄이는 값."""
        if self.objective != "floor_j4":
            return cost(placed, self.box)
        cells, j4 = floor_j4(placed, self.box)
        return cells + j4                 # J4 비율은 0 ~ 1, 칸은 정수 → 바닥이 먼저

    def start_from(self, fixed):
        """상자에 이미 있는 물건 · 막힌 자리에서 시작한다 (2026-11-30, 다시 적재)."""
        self.placed = list(fixed)
        metrics = objectives(self.placed)
        self.previous_cost = cost(self.placed, self.box, metrics)
        self.previous_envelope_cells = envelope_cells(self.placed)
        self.previous_center_distance = metrics[0]

    def check_time(self):
        if self.deadline is not None and monotonic() > self.deadline:
            raise PlanTimeout("PPO 시간 제한")

    def clearance(self, p, prefix):
        # AABB handles the broad phase and RG2 swept clearance conservatively.
        clearance = check_placement(
            p.pos_mm, p.size_mm, p.grip_axis_box, self.box, prefix,
            self.grip, self.config, p.item,
            xy_overlap=lambda other, gap: gjk_xy(p, other) <= gap+EPS)
        opening = self.grip.release_open_mm(p.grip_width_mm)
        required = self.grip.finger_need_mm + max(0., opening-p.size_mm[p.grip_axis_box])/2
        if clearance is None or clearance < required-EPS:
            return None
        for i, contact in _contacts(p, prefix):
            if contact.area > EPS and prefix[i].item.shape == "cylinder" and lying(prefix[i]):
                return None                                  # 눕힌 원통 위에는 올리지 않음 (둥근 윗면)
            lower_weight = prefix[i].item.weight_g
            if contact.area > EPS and 0 < lower_weight < p.item.weight_g:
                return None
        if not stable([*prefix, p], self.config.min_support_ratio):
            return None
        if self.accept is not None and not self.accept(p, len(prefix)+1):
            return None
        return clearance

    def verify(self, p, prefix):
        return self.clearance(p, prefix) is not None

    def _positions(self, prototype):
        size = prototype.size_mm
        anchors = list(candidate_positions(self.box, self.placed, size, self.config, self.grip))
        limit_x, limit_y = (int(d-s) for d, s in zip(self.box.inner_mm[:2], size[:2]))
        xy = dict.fromkeys([(x, y) for x, y, _ in anchors] +
                           list(product(range(0, limit_x+1, self.grid_mm),
                                        range(0, limit_y+1, self.grid_mm))))
        for x, y in xy:
            # Query the maximum occupied top over the XY footprint (height map).
            target = replace(prototype, pos_mm=(x, y, 0.))
            z = max((p.top for p in self.placed if x < p.hi(0)-EPS and
                     x+size[0] > p.pos_mm[0]+EPS and y < p.hi(1)-EPS and
                     y+size[1] > p.pos_mm[1]+EPS and
                     footprint(target).intersection(footprint(p)).area > EPS), default=0.)
            yield float(x), float(y), float(z)     # 정수면 ROS 메시지로 보낼 때 planner 가 강제 종료된다 (2026-12-01)

    def choices(self):
        # 같은 상태를 되짚을 때 다시 계산하지 않는다 (막다른 길에서 10번 반복해 수십 초 걸리던 문제, 2026-11-30)
        key = (tuple(self.placed), tuple(sorted(i.instance_id for i in self.remaining)))
        if key not in self._cache:
            self._cache[key] = self._choices()
        return self._cache[key]

    def _stack_sign(self, placement):
        """받치는 물건 중 더 가벼운 것이 있으면 -1, 받침이 있고 다 무겁거나 같으면 +1, 바닥이면 0 (2026-12-02 무게 순서).
        무게가 둘 다 있으면 무게, 하나라도 없으면(DB weight 비어 있음) 부피로 비교한다."""
        p = placement
        under = [q for q in self.placed if q is not p and abs(q.top - p.pos_mm[2]) < 1.0
                 and q.pos_mm[0] < p.hi(0) - EPS and q.hi(0) > p.pos_mm[0] + EPS
                 and q.pos_mm[1] < p.hi(1) - EPS and q.hi(1) > p.pos_mm[1] + EPS]
        if not under:
            return 0

        def lighter(q):
            wq, wp = float(q.item.weight_g or 0), float(p.item.weight_g or 0)
            return wq < wp - 1e-6 if wq > 0 and wp > 0 else q.item.volume < p.item.volume - 1e-6
        return -1 if any(lighter(q) for q in under) else 1

    def _tip_grippable(self, item, k):
        """눕히려면 세운 채 미는 축(k)과 90° 인 수평 변을 쥐어 멈춤턱 · 상자 옆으로 옮긴다 → 그 변이 그리퍼에 맞아야 함."""
        if k not in (0, 1):
            return False
        w = item.dims_mm[1 - k]
        return self.grip.min_grip_mm <= w and w + self.grip.open_margin_mm <= self.grip.max_open_mm

    def _choices(self):
        groups = []
        for item in sorted(self.remaining, key=lambda item: -item.weight_g):
            if item.push_down or item.shape not in SHAPES:
                continue
            # 세운 자세 + (눕히기 허용 시, 2026-12-02 A) 눕힌 자세: 세운 채 쥘 옆 변이 그리퍼에 맞을 때만
            axes_options = [a for a in orientations(item, self.config) if a[2] == 2 or self._tip_grippable(item, a[2])]
            if item.shape == "cylinder" and abs(item.dims_mm[0]-item.dims_mm[1]) < EPS:
                # 둥근 원통: 세운 자세 1개 + 눕힌 자세는 크기가 다른 것만 (2026-12-02: 눕힌 자세가 빠지지 않게)
                seen, kept = set(), []
                for a in axes_options:
                    s = (a[2] == 2, tuple(item.dims_mm[i] for i in a))
                    if (a[2] == 2 and any(k[2] == 2 for k in kept)) or s in seen:
                        continue
                    seen.add(s)
                    kept.append(a)
                axes_options = kept
            candidates = []
            for axes in axes_options:
                size = tuple(item.dims_mm[a] for a in axes)
                widths = [(g, item.grip_width(g)) for g in axes[:2]]
                widths = [(g, w) for g, w in widths if self.grip.min_grip_mm <= w
                          and w+self.grip.open_margin_mm <= self.grip.max_open_mm]
                if not widths or any(s > d for s, d in zip(size, self.box.inner_mm)):
                    continue
                g, w = widths[0]
                prototype = Placement(item, (0., 0., 0.), size, axes, g, axes.index(g), w, 0.)
                positions = spread(self._positions(prototype), self.limit)
                per_orientation = 0
                for pos in positions:
                    self.check_time()
                    for g, w in widths:
                        p = Placement(item, pos, size, axes, g, axes.index(g), w, 0.)
                        clearance = self.clearance(p, self.placed)
                        if clearance is not None:
                            candidates.append(replace(p, clearance_mm=clearance))
                            per_orientation += 1
                            break
                    if per_orientation >= self.limit:
                        break
            if candidates:
                groups.append(candidates)
        if self.floor_first:
            on_floor = [[p for p in g if p.pos_mm[2] < EPS] for g in groups]
            on_floor = [g for g in on_floor if g]
            return on_floor or groups
        return groups

    def reject(self):
        self.invalid_actions += 1
        self.invalid_streak += 1
        self.total_reward += INVALID_PENALTY
        return INVALID_PENALTY

    def undo(self):
        self.remaining.append(self.placed.pop().item)
        metrics = objectives(self.placed)
        self.previous_cost = cost(self.placed, self.box, metrics)
        self.previous_envelope_cells = envelope_cells(self.placed)
        self.previous_center_distance = metrics[0]

    def step(self, placement):
        lexi = self.objective == "floor_j4"
        if lexi:
            before = self._floor_terms()
            sizes = [g[0].item.volume for g in self.choices()] or [placement.item.volume]
        self.remaining.remove(placement.item)
        self.placed.append(placement)
        self.invalid_streak = 0
        metrics = objectives(self.placed)
        current = cost(self.placed, self.box, metrics)
        center_reward = floor(max(0., self.previous_center_distance - metrics[0]) / REWARD_CELL_MM)
        self.previous_center_distance = metrics[0]
        cells = envelope_cells(self.placed)
        cell_reward = self.previous_envelope_cells - cells
        if self.real_scale:
            cell_reward /= prod(ceil(d / REWARD_CELL_MM) for d in self.box.inner_mm)
            center_reward *= REWARD_CELL_MM / sqrt(sum(d*d for d in self.box.inner_mm))
        reward = 1 + self.previous_cost - current + cell_reward + center_reward
        self.previous_cost = current
        self.previous_envelope_cells = cells
        done = not self.remaining
        gain = improvement(self.placed, self.baseline, self.box, self.objective) if done and self.baseline is not None else 0.
        reward += 2*done + gain
        if lexi:                          # 점수 규칙은 phase2_reward.py (실제 로봇과 같음)
            after = self._floor_terms()
            row = {"id": placement.item.instance_id, "order": 1 if points.order_ok(placement.item.volume, sizes) else -1,
                   "stack": self._stack_sign(placement),
                   "roll": placement.item.shape == "cylinder" and lying(placement),     # 눕힌 원통 (구르면 감점 2배)
                   "floor": after[0]-before[0], "floor_cells": after[2]-before[2], "j4": after[1]-before[1], "improvement": gain, "done": done}
            # 가상 학습은 완료 점수를 마지막 물건에 준다 (실제 · 시뮬 기록은 real_rl_update.score 가 담은 물건에 나눔)
            reward = points.item_points(row["order"], points.placement_points(row["floor_cells"], row["j4"]), stack=row["stack"], final=
                                        points.final_points(gain) if done else 0.0) / points.SCALE
            self.last_row = row
        else:
            self.last_row = {"id": placement.item.instance_id}
        self.total_reward += reward
        return reward


def center_offset(env, passes=4):
    placed = list(env.placed)
    score = env.score(placed)
    links = dependencies(placed)
    for _ in range(passes):
        improved = False
        for i, p in enumerate(placed):
            for dx, dy in ((5, 0), (-5, 0), (0, 5), (0, -5)):
                x, y, z = p.pos_mm
                trial = placed[:]
                trial[i] = replace(p, pos_mm=(x+dx, y+dy, z))
                if dependencies(trial) != links or not all(
                        env.verify(q, trial[:j]) for j, q in enumerate(trial)):
                    continue
                new_score = env.score(trial)
                if new_score < score-1e-9:
                    placed, score, improved = trial, new_score, True
                    break
        if not improved:
            break
    return placed
