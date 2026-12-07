"""접근 · 파지 규칙 컨트롤러 (규칙 기준선 · 잔차 RL 공통).

(시작 자세에서) 잰 중심과 옆(닫힘 방향) 맞춤 → 가까우면 잰 값 고정 → 내려감 → 닫기. 축 방향 · yaw 는 그대로.
한 번 닫기 시작하면 끝까지 닫는다 (기준선 v1.3, 12-02 21시: 닫다가 손이 2 mm 넘게 뜨면 열고 다시 내려가는
반복이 누운 초코비 time_limit 12/12 의 원인. 실물 pick 도 닫기 명령 뒤 되돌리지 않음 [추정, 실물 코드 확인 안 함]).
기울여 잡는 물건(누운 초코비)은 시작 자세 0° 에서 잰 값으로 처음부터 잠그고 기울이며 내려간다 (기준선 v1.4,
12-02 21시: 기울인 뒤 잰 중심이 닫는 방향으로 밀려 꼭짓점을 쥠. env.start_lock).
robot_control 의 지금 규칙(grasp_geometry: 파지 깊이 min(20, 0.6 h), 수직)과 같은 생각을 스텝 행동으로 옮긴 것.
정책과 같은 정보(카메라로 잰 값 · TCP · DB 크기)만 쓴다. 높이 · 깊이 · 기울기는 env 설정
(기본 = 팀원 방식: 작업대 + DB 높이 − min(20 mm, 0.6 h), 기울기 0, 자세 = env.seen_pose).
잔차 RL 은 RuleOffsets 로 규칙의 목표(깊이 · 옆 위치 · 기울기 · 힘)만 바꾼다 (0 이면 규칙 그대로).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math

import numpy as np

from .environment import TABLE_Z

HOVER_M = 0.03
LOCK_XY_M = 0.01           # 물건 위 이만큼 안에 오면 잰 값을 고정 (실물 vision_refine: 한 번 재고 내려감)
ALIGN_SIDE_M = 0.004
ALIGN_TILT_RAD = math.radians(1.0)
FORCE_RATIO = 0.7          # 실물 설정 힘이 없는 물건의 기본: 3 N ~ 물건 힘 상한 사이의 70 %
# 손끝이 작업대 위 이만큼 아래로는 안 내려감 (잔차 2차 제약: 벌점이 아니라 잘라서 실행, 12-02 23:40).
# 규칙 기본 깊이 min(20, 0.6 h) 는 가장 낮은 마이쮸(10 mm)도 4 mm 위라 안 걸림 → 기준선 v1.6 그대로
TIP_ABOVE_TABLE_M = 0.003


@dataclass(frozen=True)
class RuleOffsets:
    """규칙 목표에 더하는 보정 (잔차 RL 의 출력). 기본값 = 규칙 그대로."""

    depth_m: float = 0.0           # + = 더 깊게 쥠
    side_m: float = 0.0            # 닫힘 방향으로 잰 중심에서 비켜 쥠
    tilt_rad: float = 0.0          # 규칙표 기울기에 더함
    force_shift: float = 0.0       # 기본 힘 비율(env.base_force_ratio, 3 N ~ 상한 사이)에 더함


RULE_SETTINGS = {"hover_m": HOVER_M, "lock_xy_m": LOCK_XY_M, "align_side_m": ALIGN_SIDE_M,
                 "height_depth_tilt": "env.config.grip (기본 팀원 방식)", "offsets": asdict(RuleOffsets())}


class RuleController:
    """한 에피소드 동안 쓰는 규칙 (잰 값 고정 상태를 가짐)."""

    def __init__(self, env, offsets: RuleOffsets = RuleOffsets()):
        self.env, self.offsets = env, offsets
        self.locked = env.start_lock   # v1.4: 기울여 잡는 물건만 값이 있음, 나머지는 None (내려가며 잠금)
        self.closing = False       # 한 번 켜지면 이 에피소드 끝까지 닫기 (v1.3)

    def action(self) -> np.ndarray:
        env, limits = self.env, self.env.config.limits
        m = self.locked or env.measurement
        tcp = env.arm.tcp()
        top = env.item_top_z(m)
        item = env.scene.items[env.product_id]
        depth = self._depth(env.grasp_depth(item, env.seen_pose, top - TABLE_Z), top)
        rule_tilt = env.grasp_tilt(item, env.seen_pose)
        tilt_error = rule_tilt + self._tilt_offset(rule_tilt) - env.tilt
        side_axis = np.array([math.cos(env.start_yaw), math.sin(env.start_yaw)])
        side_error = float((np.array(m.center_mm) / 1000 - tcp[:2]) @ side_axis) + self.offsets.side_m
        hover_z = env.tcp_z_for_tip(top + HOVER_M)
        if self.locked is None and abs(side_error) < LOCK_XY_M and tcp[2] < hover_z + 0.01:
            self.locked = m
        tilt_ready = limits.tilt_rad == 0 or abs(tilt_error) < ALIGN_TILT_RAD
        aligned = abs(side_error) < ALIGN_SIDE_M and tilt_ready
        grasp_z = env.tcp_z_for_tip(top - depth)
        target_z = grasp_z if aligned and self.locked else max(hover_z, tcp[2] - limits.move_m)
        at_depth = aligned and self.locked is not None and tcp[2] - grasp_z < 0.002
        self.closing = self.closing or at_depth
        return np.clip([side_error / limits.move_m, 0.0, (target_z - tcp[2]) / limits.move_m, 0.0,
                        _per_step(tilt_error, limits.tilt_rad), 1.0 if self.closing else -1.0,
                        2 * self._force_ratio() - 1], -1, 1)

    def _tilt_offset(self, rule_tilt: float) -> float:
        """기울기 보정은 규칙이 기울여 잡는 물건(누운 초코비)에만. 잔차 2차 (12-03 00:20, 사용자 OK):
        안 기울이는 물건에 ±10° 를 주면 7종 20판 성공 19 → 7 · 6 (대부분 unstable) [확인됨]
        → 학습 탐색이 거의 실패만 만듦. 인수인계 교훈: 물건 특화 동작은 제약으로 막는다."""
        return self.offsets.tilt_rad if rule_tilt != 0.0 else 0.0

    def _depth(self, rule_depth: float, top_z: float) -> float:
        """규칙 깊이 + 잔차 보정. 손끝이 작업대 + TIP_ABOVE_TABLE_M 아래로 가지 않게 자름."""
        deepest = top_z - TABLE_Z - TIP_ABOVE_TABLE_M
        return min(rule_depth + self.offsets.depth_m, deepest)

    def _force_ratio(self) -> float:
        return float(np.clip(self.env.base_force_ratio + self.offsets.force_shift, 0.0, 1.0))


def base_force_ratio(real_force_n: float | None, max_force_n: float, min_force_n: float) -> float:
    """실물 설정 힘(robot.yaml grip_force_n)을 3 N ~ 상한 사이 비율로. 없으면 FORCE_RATIO."""
    if real_force_n is None or max_force_n <= min_force_n:
        return FORCE_RATIO
    return float(np.clip((real_force_n - min_force_n) / (max_force_n - min_force_n), 0.0, 1.0))


def _per_step(error: float, step: float) -> float:
    """기울기 칸이 꺼져 있으면(step 0) 0."""
    return error / step if step > 0 else 0.0
