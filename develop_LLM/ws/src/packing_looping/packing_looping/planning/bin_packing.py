# 복사본 (2026-12-01): 원본 packing_planner/packing_planner/bin_packing.py — 설계 4장 '그대로' 재사용. 원본을 고치면 여기도 맞춘다.
"""온톨로지 기반 3D 적재 계획 (물건 소수 + 아이스팩).

좌표계 box_frame: 원점 = 상자 내부 바닥 모서리, x = 내부 가로, y = 내부 세로, z = 위. 단위 mm.
상자 자체의 위치는 선반 기준 좌표계로 따로 둔다(transforms.BoxPose).

탐색
  1) 투입 순서: 모든 순열
  2) 방향: z축 회전 0°/90°만 (RG2로 위에서 집으면 눕힐 수 없음)
  3) 위치 후보: 벽·기존 물건 모서리와, 거기서 손가락 여유만큼 띄운 지점
  4) 하드 제약: 상자 안 / 겹침 없음 / 지지율 / 위쪽 접근 가능 / 그리퍼 폭 / 손가락 여유
               / [온톨로지] 취급주의·귀중품·윗면 비평탄 물건 위 적재 금지
               / [온톨로지] 뜨거운 물건과 차가운 물건·아이스팩은 30mm 이상 띄움
  5) 점수(낮을수록 좋음): [온톨로지] 적재 우선순위와 다른 순서, 쌓인 높이, 무게중심, 손가락 여유, 무거운 것이 위, 그리퍼 개방폭,
               [온톨로지] 아이스팩과 차가운 물건이 덜 맞닿을수록 감점
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from itertools import permutations
from math import factorial
from typing import Iterable, Sequence

EPS = 1e-6
TOUCH_MM = 0.5
COLD_TEMPS = ("cold", "frozen")   # 냉장, 냉동
# 온도 층 규칙: 냉장·냉동은 아래층, 상온은 위층.
# 근거(팀원 제공 자료): 「국내 식품냉동창고 온도분포 실태 및 확률분포모델 분석」, 한국식품위생안전성학회지, 2019.
#   냉동창고 상·중·하단 온도를 조사한 결과 냉기가 아래로 가라앉아 자연대류·강제대류 모두 하단 온도가 가장 낮고
#   위로 갈수록 조금씩 오른다. 상자 안에서도 차가운 물건(과 아이스팩)을 아래에 모으면 냉기가 유지되기 쉽다는 가정.
TEMP_RANK = {"frozen": 0, "cold": 1, "room": 2, "hot": 3}
HOT_TEMPS = ("hot",)
PRISM_SHAPES = ("cylinder", "hex_prism")   # 세워 놓으면 윗면이 평평한 기둥형
# 바운딩 박스 대비 실제 바닥·윗면 면적 비율 (위에 올린 물건의 지지 면적 계산용)
FILL_FACTOR = {"box": 1.0, "cylinder": 0.785, "hex_prism": 0.866}
UPRIGHT_TOL_MM = 5.0                       # 가로≈세로이면 세워진 기둥으로 본다


@dataclass(frozen=True)
class Item:
    instance_id: str
    product_id: str
    dims_mm: tuple[float, float, float]   # 로컬 (x=긴 변, y=짧은 변, z=높이)
    weight_g: float = 0.0
    fragility: float = 0.0                 # 온톨로지 파손 위험도 0~1
    temperature: str = "room"              # 온톨로지 온도
    allow_tipping: bool = False
    is_icepack: bool = False
    priority: int = 0                      # 온톨로지 기반 적재 순서(작을수록 먼저)
    is_valuable: bool = False              # 온톨로지 귀중품 여부
    shape: str = "box"                     # box | cylinder | hex_prism | sphere | irregular [제안]
    grip_width_mm: float = 0.0             # 실제로 잡는 부분의 폭(짧은 변 방향). 0이면 바운딩 박스 짧은 변
    # 밀어 놓기 (2026-11-27, 예: 몽쉘 235×202×58): 눕히면 수평 두 변 모두 RG2 로 못 잡지만 가장 얇은 변(높이)은 잡힘.
    #   제어: 옆으로 세워 가장 얇은 변을 쥐고 → 상자 안 자리 한쪽 끝에 세워 놓고 → 밀어 넘어뜨려 눕힌다.
    #   계획: 상자 안에서는 눕힌 자세(dims 그대로, 높이 = 가장 얇은 변)로 배치하고 grip_width_mm = 그 두께
    push_down: bool = False
    # 집을 자리 (상자 좌표계 x, y mm, 상자 밖이어도 됨). 동작 이동 시간 계산용. 모르면 None → 이동 거리 0 으로 봄
    pick_xy_mm: tuple[float, float] | None = None
    # 무게중심 − 기하 중심 (Item 로컬 축 = dims_mm 순서, mm). DB 무게중심이 없으면 0 → 중심을 쥔다 (grip_point.py)
    com_offset_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def grip_width(self, axis_local: int) -> float:
        if axis_local == 1 and self.grip_width_mm > 0:
            return self.grip_width_mm
        return self.dims_mm[axis_local]

    @property
    def volume(self) -> float:
        x, y, z = self.dims_mm
        return x * y * z

    @property
    def is_cold(self) -> bool:
        return self.temperature in COLD_TEMPS and not self.is_icepack

    @property
    def is_hot(self) -> bool:
        return self.temperature in HOT_TEMPS

    @property
    def upright_prism(self) -> bool:
        """세워진 원통·육각기둥 (작업대에 놓인 자세 기준, 가로≈세로)."""
        return self.shape in PRISM_SHAPES and abs(self.dims_mm[0] - self.dims_mm[1]) <= UPRIGHT_TOL_MM

    @property
    def flat_top(self) -> bool:
        return self.shape == "box" or self.upright_prism

    @property
    def rolls(self) -> bool:
        """옆에서 받쳐 주지 않으면 굴러갈 수 있는 물건 (구, 눕힌 원통)."""
        return self.shape == "sphere" or (self.shape == "cylinder" and not self.upright_prism)

    @property
    def fill_factor(self) -> float:
        return FILL_FACTOR.get(self.shape, 1.0) if self.flat_top else 0.0

    def no_stack_reason(self, cfg: "PackingConfig") -> str:
        """위에 다른 물건을 올리면 안 되는 이유. 빈 문자열이면 쌓을 수 있음."""
        if self.fragility >= cfg.fragile_threshold:
            return "취급주의"
        if self.is_valuable:
            return "귀중품"
        if not self.flat_top:
            return f"윗면 비평탄({self.shape})"
        return ""


def temperature_conflict(a: Item, b: Item) -> bool:
    """뜨거운 물건과 차가운 물건(아이스팩 포함)은 붙이지 않는다. [제안] Phase 01"""
    return (a.is_hot and (b.is_cold or b.is_icepack)) or (b.is_hot and (a.is_cold or a.is_icepack))


@dataclass(frozen=True)
class Box:
    box_id: str
    inner_mm: tuple[float, float, float]

    @property
    def volume(self) -> float:
        x, y, z = self.inner_mm
        return x * y * z


@dataclass(frozen=True)
class GripperSpec:
    """OnRobot RG2 기준 기본값."""
    max_open_mm: float = 110.0
    min_grip_mm: float = 5.0
    open_margin_mm: float = 20.0       # 팀 결정(17:28): 그리퍼 여유 가로폭 20mm (벌림 폭 = 파지 폭 + 20)
    finger_clearance_mm: float = 0.0   # 배치 제약용 손가락 여유. 2026-11-27 계획: 0 (이전 10mm, 팀 결정 17:28)
                                       #   손가락이 안 들어가는 자리는 도구로 밀어 넣는다 (tool_push.py)
    finger_width_mm: float = 30.0      # [확인 필요]
    grasp_depth_mm: float = 20.0
    finger_need_mm: float = 10.0       # 손가락이 내려갈 실제 폭. 양옆이 이보다 좁으면 도구로 밀어 넣기 [확인 필요: RG2 손가락 두께]
    tool_gap_mm: float = 5.0           # 도구(판 · 자)가 물건 뒤에 들어갈 폭 [확인 필요]
    # 집기 기본 (2026-11-28): 잡는 위치(그리퍼 위치)를 TCP 중심으로 맞추고, 최대로 벌린 채 내려가 닫아서 잡는다
    approach_open_max: bool = False    # False(기본, 2026-11-28): 접근 벌림 = DB 크기로 정한 쥐는 폭 + open_margin_mm (최대 110)
                                       # True: 접근 벌림 = max_open_mm

    def approach_open_mm(self, grip_width_mm: float) -> float:
        """집으러 내려갈 때 벌림 폭."""
        if self.approach_open_max:
            return self.max_open_mm
        return min(grip_width_mm + self.open_margin_mm, self.max_open_mm)

    release_min_mm: float = 3.0        # 놓을 때 손가락이 한쪽으로 최소 이만큼은 벌어져야 물건이 빠짐 (12-04) [튜닝]

    def release_open_mm(self, grip_width_mm: float, side_gap_mm: float | None = None) -> float:
        """상자 안에서 놓을 때 벌림 폭: 쥐는 폭 + 여유 (최대 110).
        side_gap_mm = 손가락이 닫히는 축 양옆 중 좁은 틈. 주면 손가락(두께 finger_need_mm)이 그 틈 안에서만 벌어지게
        한쪽 벌림을 (틈 − 두께) 로 줄임 (12-04 실물: 늘 +20 으로 벌려 옆 물건을 건드림). 최소 release_min_mm."""
        side = self.open_margin_mm / 2.0
        if side_gap_mm is not None:
            side = min(side, max(self.release_min_mm, side_gap_mm - self.finger_need_mm))
        return min(grip_width_mm + 2.0 * side, self.max_open_mm)

    @classmethod
    def from_config(cls, g: dict | None) -> "GripperSpec":
        """robot.yaml gripper: 계획이 쓰는 값만 (없는 값은 기본). finger_thickness_mm → finger_need_mm."""
        g = g or {}
        kw = {}
        for k in ("max_open_mm", "min_grip_mm", "open_margin_mm", "finger_clearance_mm", "release_min_mm"):
            if g.get(k) is not None:
                kw[k] = float(g[k])
        if g.get("finger_thickness_mm") is not None:
            kw["finger_need_mm"] = float(g["finger_thickness_mm"])
        return cls(**kw)

    def grasp_depth_for(self, height_mm: float) -> float:
        return min(self.grasp_depth_mm, 0.6 * height_mm)


@dataclass(frozen=True)
class PackingConfig:
    tolerance_mm: float = 0.0          # 물건 · 벽 사이 최소 간격. 2026-11-27 계획: 0 (DB 상자 안쪽 실측값 사용, 이전 6mm)
    height_margin_mm: float = 0.0      # 쌓은 높이 ≤ 상자 높이 − 이 값. 2026-11-27 계획: 0 (이전 6mm)
    min_support_ratio: float = 0.7
    fragile_threshold: float = 0.7     # [제안] 이 값 이상이면 위에 적재 금지 (취급주의)
    temp_separation_mm: float = 30.0   # [제안] 뜨거운 물건 ↔ 차가운 물건·아이스팩 최소 간격
    max_orders: int = 24               # 투입 순서 후보 상한. 4개(24)까지 모든 순열, 5개 이상은 우선순위 + 맞바꾼 순서
    time_budget_s: float = 2.5         # 상자 1개당 탐색 시간 상한. 넘으면 그때까지 찾은 배치 중 고름
    allow_tipping: bool = False
    branch_limit: int = 6
    max_solutions: int = 1500
    # [5단계] 분기 한정 목적 (2026-11-27 계획 변경): ① 바닥이 가장 안 보이게 ② 배치 · 동작 이동 시간이 가장 짧게
    #   비용 = w_floor × 바닥(가장 낮은 칸) 안 덮인 비율(0~1) + w_motion_s × 예상 동작 시간(초)
    #   가장 낮은 칸을 빈칸 없이 많이 채우는 것이 먼저: 동작 1초 = 바닥 0.1% 로 작게 둬서 바닥 덮음이 같을 때 시간으로 고른다
    #   이전 목적(감싸는 부피 · 높이)과 손가락 여유 점수는 뺌
    w_floor: float = 1.0
    w_motion_s: float = 0.001
    motion_speed_mm_s: float = 60.0    # 집는 자리 ↔ 놓는 자리 수평 이동 속도. 두산 movel vel 60 (pack_sim dsr.vel) [확인 필요]
    handling_s: float = 6.0            # 물건 1개당 고정 시간: 내려가기 · 그리퍼 닫기 · 올리기 · 내려놓기 · 열기 [확인 필요]
    push_down_s: float = 8.0           # 밀어 놓기 추가 시간 (세워 놓기 → 닫고 밀기) [확인 필요]
    tool_push_s: float = 15.0          # 도구로 밀어 넣기 추가 시간 (도구 집기 → 밀기 → 도구 놓기) [확인 필요]
    finger_need_mm: float = 10.0       # 동작 시간 추정용: 손가락 자리가 이보다 좁으면 도구 밀기 시간을 더함 (GripperSpec 과 같게)
    tip_s: float = 20.0                # 밀어서 세우기 · 눕히기 추가 시간 (멈춤턱 → 밀기 → 재인식 → 다시 집기) [확인 필요]
    w_com: float = 2.0
    w_weight_order: float = 2.0
    w_grip: float = 1.0
    w_icepack: float = 4.0
    w_priority: float = 0.5
    w_valuable_wall: float = 1.0       # 귀중품이 상자 벽에 붙으면 감점 (충격 보호)
    w_roll: float = 1.5                # 둥근 물건이 옆에 기댈 곳이 없으면 감점 (굴림)
    w_cold_zone: float = 2.0           # 냉장·냉동품이 서로 떨어져 있으면 감점 (냉장품 같은 구역)
    w_same_kind: float = 0.0           # 같은 물체끼리 모으기 (주문 mode 가 같은 물체끼리일 때 켬)


@dataclass(frozen=True)
class Placement:
    item: Item
    pos_mm: tuple[float, float, float]
    size_mm: tuple[float, float, float]
    axes: tuple[int, int, int]
    grip_axis_local: int
    grip_axis_box: int
    grip_width_mm: float
    clearance_mm: float

    @property
    def top(self) -> float:
        return self.pos_mm[2] + self.size_mm[2]

    def hi(self, axis: int) -> float:
        return self.pos_mm[axis] + self.size_mm[axis]

    @property
    def tipped(self) -> bool:
        """밀어서 눕혀야 하는 배치인가 (원래 높이 축이 위를 향하지 않음)."""
        return self.axes[2] != 2

    @property
    def yaw_in_box_deg(self) -> float | None:
        if self.axes == (0, 1, 2):
            return 0.0
        if self.axes == (1, 0, 2):
            return 90.0
        return None


@dataclass
class PackingSolution:
    box: Box
    placements: list[Placement]
    score: float
    utilization: float
    icepack_contact_ratio: float


# --------------------------------------------------------------------------- 기하
def _overlap_len(a1, a2, b1, b2) -> float:
    return max(0.0, min(a2, b2) - max(a1, b1))


def _hit(a1, a2, b1, b2, gap: float = 0.0) -> bool:
    return a1 < b2 + gap - EPS and b1 < a2 + gap - EPS


def _footprint_overlap(pos, size, p: Placement) -> float:
    return (_overlap_len(pos[0], pos[0] + size[0], p.pos_mm[0], p.hi(0))
            * _overlap_len(pos[1], pos[1] + size[1], p.pos_mm[1], p.hi(1)))


def supporters(pos, size, placed: Sequence[Placement]) -> list[tuple[Placement, float]]:
    """pos 바로 아래에서 받쳐 주는 물건과 맞닿은 면적."""
    if pos[2] < TOUCH_MM:
        return []
    out = []
    for p in placed:
        if abs(p.top - pos[2]) <= TOUCH_MM:
            a = _footprint_overlap(pos, size, p) * (p.item.fill_factor or 1.0)
            if a > 0:
                out.append((p, a))
    return out


def orientations(item: Item, cfg: PackingConfig) -> list[tuple[int, int, int]]:
    """axes[i] = 상자 축 i 방향에 놓이는 상품 로컬 축. axes[2] = 위를 향하는 축.

    기본: 세운 그대로 z축 회전 0°/90° 두 가지 (axes[2] == 2).
    눕히기 허용(밀어서 넘어뜨리기, 기본 off): 6가지. 한 번 밀면 로컬 x 또는 y 축이 위를 향하게 되고,
    거기에 z축 회전 0°/90° 를 더하면 6가지 모두 나온다 (grasp.plan_tipped_motion 참고).
    """
    if cfg.allow_tipping and item.allow_tipping:
        return list(dict.fromkeys(permutations(range(3))))
    return [(0, 1, 2), (1, 0, 2)]


# --------------------------------------------------------------------------- 제약
def _finger_side_free(pos, size, a: int, box: Box, placed, grip: GripperSpec) -> float:
    b = 1 - a
    cb = pos[b] + size[b] / 2.0
    b1, b2 = cb - grip.finger_width_mm / 2.0, cb + grip.finger_width_mm / 2.0
    z_lo = pos[2] + size[2] - grip.grasp_depth_for(size[2])
    lo_free = pos[a]
    hi_free = box.inner_mm[a] - (pos[a] + size[a])
    for p in placed:
        if p.top <= z_lo + EPS or not _hit(b1, b2, p.pos_mm[b], p.hi(b)):
            continue
        if p.hi(a) <= pos[a] + EPS:
            lo_free = min(lo_free, pos[a] - p.hi(a))
        elif p.pos_mm[a] >= pos[a] + size[a] - EPS:
            hi_free = min(hi_free, p.pos_mm[a] - (pos[a] + size[a]))
        else:
            return -1.0
    return min(lo_free, hi_free)


# =============================================================================================
# [2단계 측정 오차] + [7단계 검사]에서 쓰는 하드 제약 검사. 모든 배치 방식(exact·ems·rule·search)이 공통으로 쓴다
#   ① 상자 안 (벽 간격 tolerance_mm=6, 높이 여유 height_margin_mm=6)
#   ② 다른 물건과 겹치지 않음 (수평 간격 6mm)
#   ③ 위에서 내려놓을 수 있음 (목표 위치 위가 비어 있음)
#   ④ 지지율 70% 이상 (공중에 뜨지 않음)
#   ⑤ 위 적재 금지 물건 위 금지 (Phase 3: 취급주의·귀중품, Phase 2: 비평탄)
#   ⑥ 냉장·냉동품은 상온 물건 위 금지 (Phase 1 온도 층)
#   ⑦ RG2 손가락 공간 (팀 결정 16:58 로 기본 0mm)
# =============================================================================================
def check_placement(pos, size, grip_axis_box: int, box: Box, placed: Sequence[Placement],
                    grip: GripperSpec, cfg: PackingConfig, item: Item | None = None) -> float | None:
    """하드 제약을 모두 통과하면 손가락 여유(mm), 아니면 None."""
    tol = cfg.tolerance_mm
    W, D, H = box.inner_mm
    if (pos[0] < tol - EPS or pos[1] < tol - EPS or pos[2] < -EPS
            or pos[0] + size[0] > W - tol + EPS or pos[1] + size[1] > D - tol + EPS
            or pos[2] + size[2] > H - cfg.height_margin_mm + EPS):
        return None
    hi = (pos[0] + size[0], pos[1] + size[1], pos[2] + size[2])
    for p in placed:
        if (_hit(pos[0], hi[0], p.pos_mm[0], p.hi(0), tol)
                and _hit(pos[1], hi[1], p.pos_mm[1], p.hi(1), tol)
                and _hit(pos[2], hi[2], p.pos_mm[2], p.top)):
            return None
        if (_hit(pos[0], hi[0], p.pos_mm[0], p.hi(0)) and _hit(pos[1], hi[1], p.pos_mm[1], p.hi(1))
                and p.pos_mm[2] >= hi[2] - EPS):
            return None
        # 온톨로지 규칙(온도): 뜨거운 ↔ 차가운·아이스팩은 수평으로 temp_separation_mm 이상 띄움
        if item is not None and temperature_conflict(item, p.item):
            sep = cfg.temp_separation_mm
            if _hit(pos[0], hi[0], p.pos_mm[0], p.hi(0), sep) and _hit(pos[1], hi[1], p.pos_mm[1], p.hi(1), sep):
                return None
    sup = supporters(pos, size, placed)
    if pos[2] >= TOUCH_MM:
        if sum(a for _, a in sup) / (size[0] * size[1]) < cfg.min_support_ratio:
            return None
        # 온톨로지 규칙: 취급주의·귀중품·윗면이 평평하지 않은 물건 위에는 올리지 않는다
        if any(p.item.no_stack_reason(cfg) for p, _ in sup):
            return None
        # 온톨로지 규칙(온도 층): 냉장·냉동품은 상온 물건 위에 올리지 않는다 (차가운 것이 아래층)
        if item is not None and any(TEMP_RANK.get(item.temperature, 2) < TEMP_RANK.get(p.item.temperature, 2)
                                    and not p.item.is_icepack for p, _ in sup):
            return None
    free = _finger_side_free(pos, size, grip_axis_box, box, placed, grip)
    if free < grip.finger_clearance_mm - EPS:
        return None
    return free


# --------------------------------------------------------------------------- 아이스팩
def icepack_contact_ratio(placements: Sequence[Placement], tol_mm: float) -> float:
    """아이스팩 면 중 차가운 물건과 맞닿은 면적 비율(0~1). 아이스팩·차가운 물건이 없으면 0."""
    ices = [p for p in placements if p.item.is_icepack]
    colds = [p for p in placements if p.item.is_cold]
    if not ices or not colds:
        return 0.0
    gap_max = tol_mm + 2.0
    total = contact = 0.0
    for ice in ices:
        sx, sy, sz = ice.size_mm
        total += 2 * sx * sy
        for c in colds:
            # 위·아래 접촉
            if abs(c.pos_mm[2] - ice.top) <= TOUCH_MM or abs(ice.pos_mm[2] - c.top) <= TOUCH_MM:
                contact += _footprint_overlap(ice.pos_mm, ice.size_mm, c)
            # 옆면 접촉
            for a in (0, 1):
                b = 1 - a
                gap = max(c.pos_mm[a] - ice.hi(a), ice.pos_mm[a] - c.hi(a))
                if -EPS <= gap <= gap_max:
                    contact += (_overlap_len(ice.pos_mm[b], ice.hi(b), c.pos_mm[b], c.hi(b))
                                * _overlap_len(ice.pos_mm[2], ice.top, c.pos_mm[2], c.top))
    return min(contact / total, 1.0) if total > 0 else 0.0


# --------------------------------------------------------------------------- 탐색
def candidate_positions(box: Box, placed: Sequence[Placement], size, cfg: PackingConfig,
                        grip: GripperSpec) -> Iterable[tuple[float, float, float]]:
    tol, fc = cfg.tolerance_mm, grip.finger_clearance_mm

    def axis_values(axis: int) -> list[float]:
        L = box.inner_mm[axis]
        vals = {tol, tol + fc, L - tol - size[axis], L - tol - fc - size[axis]}
        for p in placed:
            vals |= {p.hi(axis) + tol, p.hi(axis) + tol + fc,
                     p.pos_mm[axis] - tol - size[axis], p.pos_mm[axis] - tol - fc - size[axis]}
        return sorted(round(v, 3) for v in vals if v >= tol - EPS)

    xs, ys = axis_values(0), axis_values(1)
    zs = sorted({0.0} | {round(p.top, 3) for p in placed})
    for z in zs:
        for y in ys:
            for x in xs:
                yield (x, y, z)


# --------------------------------------------------------------------------- [5단계] 목적: 바닥 덮기 · 동작 시간
def floor_area(box: Box) -> float:
    return box.inner_mm[0] * box.inner_mm[1]


def floor_covered_mm2(placements: Sequence[Placement]) -> float:
    """바닥(z = 0)에 놓인 물건이 덮은 면적. 물건끼리는 겹치지 않으므로 바닥 면적 합."""
    return sum(p.size_mm[0] * p.size_mm[1] for p in placements if p.pos_mm[2] <= EPS)


def floor_uncovered_ratio(box: Box, placements: Sequence[Placement]) -> float:
    """위에서 봤을 때 바닥이 보이는 비율 (0 = 바닥이 다 덮임, 1 = 아무것도 없음)."""
    return max(0.0, 1.0 - floor_covered_mm2(placements) / floor_area(box))


def _dist_mm(a: tuple[float, float], b: tuple[float, float]) -> float:
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def item_motion_s(p: Placement, cfg: PackingConfig) -> float:
    """물건 1개 예상 동작 시간: 집는 자리 → 놓는 자리 왕복 이동 + 고정 동작 + 밀기 동작.
    왕복으로 보는 이유: 다음 물건도 작업대에서 집으므로 놓은 뒤 작업대 쪽으로 돌아간다."""
    t = cfg.handling_s
    if p.item.push_down:
        t += cfg.push_down_s
    if p.tipped:
        t += cfg.tip_s
    if not p.item.push_down and p.clearance_mm < cfg.finger_need_mm - EPS:
        t += cfg.tool_push_s                   # 손가락 자리가 좁음 → 도구로 밀어 넣기
    if p.item.pick_xy_mm is not None:
        c = (p.pos_mm[0] + p.size_mm[0] / 2.0, p.pos_mm[1] + p.size_mm[1] / 2.0)
        t += 2.0 * _dist_mm(p.item.pick_xy_mm, c) / max(cfg.motion_speed_mm_s, EPS)
    return t


def item_motion_lower_s(it: Item, box: Box, cfg: PackingConfig) -> float:
    """아직 안 놓은 물건의 최소 동작 시간 (가지치기용 하한): 상자 안에서 집는 자리와 가장 가까운 점까지 왕복."""
    t = cfg.handling_s + (cfg.push_down_s if it.push_down else 0.0)
    if it.pick_xy_mm is not None:
        x, y = it.pick_xy_mm
        nx = min(max(x, 0.0), box.inner_mm[0])
        ny = min(max(y, 0.0), box.inner_mm[1])
        t += 2.0 * _dist_mm((x, y), (nx, ny)) / max(cfg.motion_speed_mm_s, EPS)
    return t


def motion_time_s(placements: Sequence[Placement], cfg: PackingConfig) -> float:
    return sum(item_motion_s(p, cfg) for p in placements)


def plan_cost(box: Box, placements: Sequence[Placement], cfg: PackingConfig,
              fixed_n: int = 0) -> float:
    """[5단계] 분기 한정 비용 (작을수록 좋음). fixed_n: 앞쪽 고정 물건 수 (재계획, 이미 놓았으므로 시간에서 뺌)."""
    return (cfg.w_floor * floor_uncovered_ratio(box, placements)
            + cfg.w_motion_s * motion_time_s(list(placements)[fixed_n:], cfg))


def max_footprint_mm2(it: Item, cfg: PackingConfig) -> float:
    """허용된 방향 중 바닥에 놓았을 때 가장 넓은 면적 (가지치기 하한용)."""
    return max(it.dims_mm[a[0]] * it.dims_mm[a[1]] for a in orientations(it, cfg))


def score_solution(box: Box, placements: Sequence[Placement], grip: GripperSpec,
                   cfg: PackingConfig) -> tuple[float, float]:
    H = box.inner_mm[2]
    floor_term = floor_uncovered_ratio(box, placements)
    motion_term = motion_time_s(placements, cfg)

    def mass(p: Placement) -> float:
        return p.item.weight_g if p.item.weight_g > 0 else p.item.volume

    total = sum(mass(p) for p in placements)
    com_z = sum(mass(p) * (p.pos_mm[2] + p.size_mm[2] / 2) for p in placements) / total / H
    heavy_on_top = sum(1 for up in placements for lo, _ in supporters(up.pos_mm, up.size_mm, placements)
                       if mass(up) > mass(lo))
    grip_term = max((p.grip_width_mm + grip.open_margin_mm) / grip.max_open_mm for p in placements)

    has_ice = any(p.item.is_icepack for p in placements)
    has_cold = any(p.item.is_cold for p in placements)
    ice_ratio = icepack_contact_ratio(placements, cfg.tolerance_mm)
    ice_term = (1.0 - ice_ratio) if (has_ice and has_cold) else 0.0

    tol = cfg.tolerance_mm
    W, D = box.inner_mm[0], box.inner_mm[1]

    def at_wall(p: Placement) -> bool:
        return (p.pos_mm[0] <= tol + 1 or p.pos_mm[1] <= tol + 1
                or p.hi(0) >= W - tol - 1 or p.hi(1) >= D - tol - 1)

    valuable_wall = sum(1 for p in placements if p.item.is_valuable and at_wall(p))

    def leans(p: Placement) -> bool:  # 옆에 벽이나 다른 물건이 있어 굴러가지 않는가
        if at_wall(p):
            return True
        for q in placements:
            if q is p:
                continue
            for a in (0, 1):
                b = 1 - a
                gap = max(q.pos_mm[a] - p.hi(a), p.pos_mm[a] - q.hi(a))
                if (-EPS <= gap <= tol + 2.0 and _overlap_len(p.pos_mm[b], p.hi(b), q.pos_mm[b], q.hi(b)) > 0
                        and _overlap_len(p.pos_mm[2], p.top, q.pos_mm[2], q.top) > 0):
                    return True
        return False

    rolling = sum(1 for p in placements if p.item.rolls and not leans(p))

    def touching(a: Placement, b: Placement) -> bool:
        gap = max(b.pos_mm[0] - a.hi(0), a.pos_mm[0] - b.hi(0), b.pos_mm[1] - a.hi(1), a.pos_mm[1] - b.hi(1),
                  b.pos_mm[2] - a.top, a.pos_mm[2] - b.top)
        return gap <= tol + 2.0

    def isolated_ratio(group: list[Placement]) -> float:
        if len(group) < 2:
            return 0.0
        return sum(1 for a in group if not any(touching(a, b) for b in group if b is not a)) / len(group)

    cold_zone = isolated_ratio([p for p in placements if p.item.is_cold])
    kinds: dict[str, list[Placement]] = {}
    for p in placements:
        kinds.setdefault(p.item.product_id, []).append(p)
    same_kind = sum(isolated_ratio(g) for g in kinds.values())

    n = len(placements)
    inversions = sum(1 for i in range(n) for j in range(i + 1, n)
                     if placements[i].item.priority > placements[j].item.priority)
    prio_term = inversions / (n * (n - 1) / 2) if n > 1 else 0.0

    score = (cfg.w_cold_zone * cold_zone + cfg.w_same_kind * same_kind
             + cfg.w_valuable_wall * valuable_wall + cfg.w_roll * rolling
             + cfg.w_priority * prio_term + cfg.w_floor * floor_term + cfg.w_motion_s * motion_term + cfg.w_com * com_z
             + cfg.w_weight_order * heavy_on_top + cfg.w_grip * grip_term + cfg.w_icepack * ice_term)
    return score, ice_ratio


def candidate_orders(items: Sequence[Item], max_orders: int) -> list[tuple[Item, ...]]:
    """투입 순서 후보. 적으면 모든 순열, 많으면 우선순위 순서 + 두 개씩 맞바꾼 순서."""
    if factorial(len(items)) <= max_orders:
        return list(permutations(items))
    base = sorted(items, key=lambda i: i.priority)
    out = [tuple(base)]
    for i in range(len(base)):
        for j in range(i + 1, len(base)):
            if len(out) >= max_orders:
                return out
            sw = list(base)
            sw[i], sw[j] = sw[j], sw[i]
            out.append(tuple(sw))
    return out


def pack_items(items: Sequence[Item], box: Box, grip: GripperSpec,
               cfg: PackingConfig) -> list[PackingSolution]:
    """상자 하나에 대해 가능한 배치를 점수순(좋은 것 먼저)으로 반환."""
    if sum(i.volume for i in items) > box.volume + EPS:
        return []
    solutions: dict[tuple, PackingSolution] = {}
    orders = candidate_orders(items, cfg.max_orders)
    per_order_cap = max(1, cfg.max_solutions // len(orders))
    branch = cfg.branch_limit if len(items) <= 4 else min(cfg.branch_limit, 4)
    deadline = time.monotonic() + cfg.time_budget_s

    def search(order, k: int, placed: list[Placement], found: list[int]) -> None:
        if found[0] >= per_order_cap or time.monotonic() > deadline:
            return
        if k == len(order):
            key = tuple((p.item.instance_id, p.pos_mm, p.size_mm) for p in placed)
            if key not in solutions:
                score, ice = score_solution(box, placed, grip, cfg)
                vol = sum(p.item.volume for p in placed)
                solutions[key] = PackingSolution(box, list(placed), score, vol / box.volume, ice)
                found[0] += 1
            return
        item = order[k]
        cands: dict[tuple, Placement] = {}
        for axes in orientations(item, cfg):
            size = tuple(float(item.dims_mm[a]) for a in axes)
            if any(size[i] > box.inner_mm[i] for i in range(3)):
                continue
            for g in (0, 1, 2):   # 2 = 눕힌 경우 원래 높이 축이 수평이 됨
                gb = axes.index(g)
                if gb == 2:
                    continue
                width = item.grip_width(g)
                if width < grip.min_grip_mm or width + grip.open_margin_mm > grip.max_open_mm:
                    continue
                for pos in candidate_positions(box, placed, size, cfg, grip):
                    free = check_placement(pos, size, gb, box, placed, grip, cfg, item)
                    if free is None:
                        continue
                    ck = (pos, size)
                    if ck not in cands or cands[ck].clearance_mm < free:
                        cands[ck] = Placement(item, pos, size, axes, g, gb, width, free)
        ranked = sorted(cands.values(),
                        key=lambda p: (p.pos_mm[2], p.pos_mm[1] + p.pos_mm[0], -p.clearance_mm))
        for pl in ranked[:branch]:
            placed.append(pl)
            search(order, k + 1, placed, found)
            placed.pop()

    for order in orders:
        search(order, 0, [], [0])
    return sorted(solutions.values(), key=lambda s: s.score)


def reorder_by_priority(placements: Sequence[Placement], box: Box, grip: GripperSpec,
                        cfg: PackingConfig, key=None, fixed: Sequence[Placement] = ()) -> list[Placement]:
    """같은 배치를 유지한 채 적재 '순서'만 (높이, 우선순위) 순으로 바꾼다.

    아래층이 먼저, 같은 층에서는 온톨로지 우선순위(냉동→냉장→상온 등) 순. 바꾼 순서에서
    하나라도 제약(손가락 여유·지지)을 어기면 원래 순서를 그대로 쓴다.
    """
    key = key or (lambda p: (round(p.pos_mm[2], 1), p.item.priority))
    cand = sorted(placements, key=key)
    done: list[Placement] = []
    for p in cand:
        free = check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, box, list(fixed) + done, grip, cfg, p.item)
        if free is None:
            return list(placements)
        done.append(Placement(p.item, p.pos_mm, p.size_mm, p.axes, p.grip_axis_local, p.grip_axis_box,
                              p.grip_width_mm, free))
    return done
