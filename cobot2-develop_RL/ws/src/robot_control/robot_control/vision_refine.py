"""손목 카메라 깊이 영상으로 집기 직전 물건 위치 보정. ROS · DSR_ROBOT2 를 import 하지 않는다.

순서 (물건 바로 위 '촬영 자세' 에서 깊이 영상 1장)
  1. 깊이 픽셀 → 카메라 좌표 (mm)        x = (u − ppx) · d / fx,  y = (v − ppy) · d / fy,  z = d
  2. 카메라 → BASE                        T_base_cam = T_base_tcp · T_tcp_cam
       T_base_tcp = 촬영 순간 get_current_posx, T_tcp_cam = Hand-Eye 보정값
  3. 물건 점만 남김                       작업면 + min_height 보다 높고 물건 윗면 + 25 보다 낮으며,
                                          인지 위치 둘레(반 대각선 + search_margin) 안
  4. 위에서 본 높이 지도 (grid_mm 한 칸) → 덩어리 나누기 → 인지 위치에 가장 가까운 덩어리
  5. cv2.minAreaRect → 실제 중심 · 긴 변 방향(yaw) · 크기
  6. 인지 값과 비교: 차이가 크면 VISION_MISMATCH (다른 물건을 봤거나 인지 오차가 큼 → 집지 않음)

크기 · 높이는 인지 · DB 값을 그대로 쓰고, 중심 · yaw 만 바꾼다 (윗면 높이는 로그로만 남김).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import cv2
import numpy as np

from .reach import ArmModel, horizontal_distance_mm, max_tcp_z_mm
from .task import ItemSpec
from .transforms import TOOL_DOWN_B_DEG, fold_parallel_wrist, posx_to_matrix, wrap_deg

TOP_MARGIN_MM = 25.0   # 물건 윗면보다 이만큼 높은 점은 버림 (그리퍼 손가락 · 키 큰 옆 물건)


class VisionError(Exception):
    """카메라로 보정할 수 없다. code: VISION_FAILED (못 봄) | VISION_MISMATCH (인지 값과 다름)."""

    def __init__(self, code: str, message: str):
        super().__init__(f'{code}: {message}')
        self.code = code


@dataclass(frozen=True)
class CameraIntrinsics:
    """카메라 내부값 (camera_info 의 k 행렬)."""
    fx: float
    fy: float
    ppx: float
    ppy: float

    @classmethod
    def from_k(cls, k) -> 'CameraIntrinsics':
        return cls(fx=float(k[0]), fy=float(k[4]), ppx=float(k[2]), ppy=float(k[5]))


@dataclass(frozen=True)
class VisionConfig:
    """robot.yaml 의 vision · table · robot.tcp_offset_mm."""
    grid_mm: float
    min_height_mm: float
    search_margin_mm: float
    min_points: int
    max_offset_mm: float
    max_yaw_diff_deg: float
    max_size_diff_mm: float
    camera_above_table_mm: float
    min_camera_to_top_mm: float
    depth_unit_mm: float
    table_z_mm: float
    tcp_to_camera: np.ndarray        # 4×4, TCP(손끝) 좌표계 → 카메라 좌표계 (mm)
    z_correction_mm: float = 0.0     # 카메라로 잰 점 높이에 더할 값 (작업대 실측과 맞추는 임시 보정)

    @classmethod
    def from_config(cls, cfg: dict) -> 'VisionConfig':
        v = cfg['vision']
        hand_eye = np.array(v['T_gripper2camera'], dtype=float)
        if v['hand_eye_frame'] == 'flange':
            # 보정이 플랜지 기준이면 TCP 기준으로 바꿈: T_tcp_cam = T_flange_tcp⁻¹ · T_flange_cam
            hand_eye = np.linalg.inv(posx_to_matrix(cfg['robot']['tcp_offset_mm'])) @ hand_eye
        elif v['hand_eye_frame'] != 'tcp':
            raise ValueError(f"vision.hand_eye_frame 은 tcp 또는 flange: {v['hand_eye_frame']!r}")
        return cls(
            grid_mm=float(v['grid_mm']),
            min_height_mm=float(v['min_height_mm']),
            search_margin_mm=float(v['search_margin_mm']),
            min_points=int(v['min_points']),
            max_offset_mm=float(v['max_offset_mm']),
            max_yaw_diff_deg=float(v['max_yaw_diff_deg']),
            max_size_diff_mm=float(v['max_size_diff_mm']),
            camera_above_table_mm=float(v['camera_above_table_mm']),
            min_camera_to_top_mm=float(v['min_camera_to_top_mm']),
            depth_unit_mm=float(v['depth_unit_mm']),
            table_z_mm=float(cfg['table']['z_mm']),
            tcp_to_camera=hand_eye,
            z_correction_mm=float(v.get('z_correction_mm', 0.0)),
        )

    @property
    def camera_above_tcp_mm(self) -> float:
        """그리퍼가 아래를 볼 때 카메라가 손끝보다 얼마나 위에 있는지 (TCP z 축이 아래를 봄)."""
        return -float(self.tcp_to_camera[2, 3])


@dataclass(frozen=True)
class RefineResult:
    """보정 결과 (BASE, mm · deg)."""
    center_mm: tuple[float, float]
    yaw_deg: float
    size_mm: tuple[float, float]      # 윤곽 사각형 (긴 변, 짧은 변)
    top_z_mm: float                   # 물건 점 높이의 90 백분위
    points: int
    offset_mm: float                  # 인지 중심과의 거리
    yaw_diff_deg: float               # 인지 yaw 와의 차이 (180° 대칭 고려)
    grasp_shift_xy: tuple[float, float] = (0.0, 0.0)   # 무게중심 쪽으로 옮겨 잡는 BASE 이동 (pose_trials)

    def summary(self) -> str:
        x, y = self.center_mm
        return (f'중심 ({x:.1f}, {y:.1f}) · yaw {self.yaw_deg:.1f}° · '
                f'윤곽 {self.size_mm[0]:.0f} × {self.size_mm[1]:.0f} · 윗면 Z {self.top_z_mm:.1f} · '
                f'점 {self.points} · 이동 {self.offset_mm:.1f} mm · 회전 {self.yaw_diff_deg:.1f}°')


# ---------------------------------------------------------------- 촬영 자세
def look_wrist_deg(item: ItemSpec) -> float:
    """촬영할 때 손목 각도: 물건 긴 변이 영상 가로(시야가 넓은 쪽)를 따라가게 한다.

    Hand-Eye 회전이 거의 diag(−1, −1, 1) → 카메라 x 축(영상 가로) = 손끝 −x 축.
    아래를 보는 posx [x, y, z, A, 180, 0] 의 손끝 x 축은 BASE 에서 A + 180° 방향이므로 A = 물건 yaw.
    (잡을 때 손목은 긴 변과 90° 이므로, 촬영 자세 → 접근점 직선 이동 중에 손목이 돌아간다)
    D435i 컬러 시야 69° × 42° [추정: 사양] → 카메라 ~ 윗면 245 mm 에서 가로 약 ±168, 세로 약 ±94 mm
    """
    return fold_parallel_wrist(item.yaw_deg)


def look_wrist_candidates(item: ItemSpec) -> list[float]:
    """촬영 손목 후보 2개: 물건 yaw 와 yaw + 180°.

    둘 다 긴 변이 영상 가로를 따라가지만, 카메라가 손끝의 반대편에 온다 (카메라는 손끝 옆 약 (32, 77) mm).
    카메라를 물건 위에 맞추려면 손끝이 카메라 반대쪽으로 가야 하므로, 멀리 있는 물건은
    한쪽 방향이 도달 범위를 넘을 수 있다 → 다른 방향으로 다시 시도한다.
    """
    first = look_wrist_deg(item)
    return [first, wrap_deg(first + 180.0)]


def look_posx(item: ItemSpec, wrist_deg: float, min_tcp_z_mm: float, vcfg: VisionConfig,
              arm: ArmModel, center_camera: bool = True) -> list[float]:
    """물건 위 촬영 자세: 카메라가 물건 중심 바로 위, 작업면에서 camera_above_table 높이.

    팔 높이 한도를 넘으면 한도까지만 올리고, min_tcp_z(집기 접근점 높이)보다는 낮추지 않는다.
    카메라와 물건 윗면이 너무 가까우면 (깊이 최소 거리) VISION_FAILED.
    center_camera=False 면 손끝을 물건 바로 위에 둔다 (물건은 영상 가운데에서 약 80 mm 옆에 보임).
    """
    cam_above = vcfg.camera_above_tcp_mm
    want_z = vcfg.table_z_mm + vcfg.camera_above_table_mm - cam_above
    x, y = item.center_mm
    if center_camera:
        # 카메라가 손끝 옆으로 떨어져 있으므로, 카메라가 물건 위에 오도록 손끝 x, y 를 옮긴다
        trial = posx_to_matrix(camera_posx(x, y, want_z, wrist_deg))
        cam_xy = (trial @ vcfg.tcp_to_camera)[:2, 3]
        x, y = x - (cam_xy[0] - x), y - (cam_xy[1] - y)
    z = min(want_z, max_tcp_z_mm(horizontal_distance_mm(x, y), arm))
    z = max(z, min_tcp_z_mm)
    gap = z + cam_above - (vcfg.table_z_mm + item.height_mm)
    if gap < vcfg.min_camera_to_top_mm:
        raise VisionError('VISION_FAILED',
                          f'{item.name}: 촬영 자세에서 카메라 ~ 윗면 {gap:.0f} mm < '
                          f'최소 {vcfg.min_camera_to_top_mm:.0f} mm (팔 높이 한도 때문에 더 못 올림)')
    return camera_posx(x, y, z, wrist_deg)


def camera_posx(x_mm: float, y_mm: float, z_mm: float, wrist_deg: float) -> list[float]:
    """아래를 보는 촬영 자세. 그리퍼용 tool_down_posx 와 달리 손목을 (−90°, 90°] 로 접지 않는다.

    그리퍼는 180° 돌려도 같은 선을 쥐지만, 카메라는 손끝 옆에 있어 180° 돌리면 반대편으로 간다.
    """
    return [x_mm, y_mm, z_mm, wrap_deg(wrist_deg), TOOL_DOWN_B_DEG, 0.0]


# ---------------------------------------------------------------- 1 ~ 2. 깊이 → BASE 점
def depth_to_mm(depth: np.ndarray, unit_mm: float) -> np.ndarray:
    """깊이 영상 → mm (float). 32FC1 (m) 이면 × 1000, 정수형이면 × unit_mm."""
    if np.issubdtype(depth.dtype, np.floating):
        return np.nan_to_num(depth.astype(float) * 1000.0)
    return depth.astype(float) * unit_mm


def depth_to_base_points(depth_mm: np.ndarray, intr: CameraIntrinsics, tcp_posx,
                         vcfg: VisionConfig) -> np.ndarray:
    """깊이 영상 (mm) → BASE 좌표 점 N × 3 (mm). 깊이 0 은 버린다."""
    v, u = np.nonzero(depth_mm > 0)
    d = depth_mm[v, u]
    cam = np.stack([(u - intr.ppx) * d / intr.fx, (v - intr.ppy) * d / intr.fy, d], axis=1)
    base_cam = posx_to_matrix(tcp_posx) @ vcfg.tcp_to_camera
    points = cam @ base_cam[:3, :3].T + base_cam[:3, 3]
    if vcfg.z_correction_mm:
        points[:, 2] += vcfg.z_correction_mm
    return points


# ---------------------------------------------------------------- 3 ~ 6. 물건 찾기
def refine_item(item: ItemSpec, points: np.ndarray, vcfg: VisionConfig, *,
                yaw_symmetry_deg: float = 180.0) -> RefineResult:
    """BASE 점들에서 item 을 찾아 실제 중심 · yaw 를 잰다. 못 찾거나 많이 다르면 VisionError."""
    cx, cy = item.center_mm
    radius = math.hypot(item.length_mm, item.width_mm) / 2.0 + vcfg.search_margin_mm
    z_low = vcfg.table_z_mm + vcfg.min_height_mm
    z_high = vcfg.table_z_mm + item.height_mm + TOP_MARGIN_MM
    near = np.hypot(points[:, 0] - cx, points[:, 1] - cy) <= radius
    obj = points[near & (points[:, 2] > z_low) & (points[:, 2] < z_high)]
    if len(obj) < vcfg.min_points:
        raise VisionError('VISION_FAILED', f'{item.name}: 물건 점 {len(obj)} 개 < {vcfg.min_points}')

    blob_cells, origin, in_blob = nearest_blob(obj, (cx, cy), radius, vcfg.grid_mm)
    (bx, by), (w, h), _ = cv2.minAreaRect(blob_cells.astype(np.float32))
    corners = cv2.boxPoints(((bx, by), (w, h), _))
    long_vec = _long_edge(corners)
    center = (origin[0] + (bx + 0.5) * vcfg.grid_mm, origin[1] + (by + 0.5) * vcfg.grid_mm)
    size = (max(w, h) + 1.0) * vcfg.grid_mm, (min(w, h) + 1.0) * vcfg.grid_mm
    measured_yaw = math.degrees(math.atan2(long_vec[1], long_vec[0]))
    # 회전 대칭이 있는 물건은 첫 자세에 가장 가까운 동치 각도를 사용한다.
    if yaw_symmetry_deg == 0.0:
        yaw_delta = 0.0
    else:
        yaw_delta = math.remainder(measured_yaw - item.yaw_deg, yaw_symmetry_deg)
    yaw = fold_parallel_wrist(item.yaw_deg + yaw_delta)
    result = RefineResult(
        center_mm=(float(center[0]), float(center[1])),
        yaw_deg=float(yaw),
        size_mm=(float(size[0]), float(size[1])),
        top_z_mm=float(np.percentile(in_blob[:, 2], 90)) if len(in_blob) else float('nan'),
        points=int(len(in_blob)),
        offset_mm=float(math.hypot(center[0] - cx, center[1] - cy)),
        yaw_diff_deg=abs(yaw_delta),
    )
    _check_against_item(item, result, vcfg)
    return result


def refined_item(item: ItemSpec, result: RefineResult) -> ItemSpec:
    """보정한 중심 · yaw 로 바꾼 ItemSpec (크기 · 높이 · 힘은 그대로)."""
    return replace(item, center_mm=result.center_mm, yaw_deg=result.yaw_deg)


# ---------------------------------------------------------------- 내부 도우미
def nearest_blob(obj: np.ndarray, center, radius: float, grid: float):
    """점 → 위에서 본 지도 (칸 = grid) → center 에 가장 가까운 덩어리.

    돌려주는 값: (덩어리 칸 좌표 (col, row) 목록, 지도 원점 (x, y) mm, 덩어리에 든 점들)
    """
    origin = (center[0] - radius, center[1] - radius)
    size = int(math.ceil(2 * radius / grid)) + 1
    cols = np.clip(((obj[:, 0] - origin[0]) / grid).astype(int), 0, size - 1)
    rows = np.clip(((obj[:, 1] - origin[1]) / grid).astype(int), 0, size - 1)
    mask = np.zeros((size, size), np.uint8)
    mask[rows, cols] = 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))   # 깊이 구멍 메우기
    count, labels, _, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count <= 1:
        raise VisionError('VISION_FAILED', '물건 덩어리를 찾지 못함')
    target = np.array([(center[0] - origin[0]) / grid, (center[1] - origin[1]) / grid])
    best = 1 + int(np.argmin(np.linalg.norm(centroids[1:] - target, axis=1)))
    rows_b, cols_b = np.nonzero(labels == best)
    in_blob = obj[labels[rows, cols] == best]
    return np.stack([cols_b, rows_b], axis=1), origin, in_blob


def _long_edge(corners: np.ndarray) -> np.ndarray:
    """사각형 꼭짓점 4개 → 긴 변 방향 벡터."""
    edge_a, edge_b = corners[1] - corners[0], corners[2] - corners[1]
    return edge_a if np.linalg.norm(edge_a) >= np.linalg.norm(edge_b) else edge_b


def _check_against_item(item: ItemSpec, result: RefineResult, vcfg: VisionConfig) -> None:
    if result.points < vcfg.min_points:
        raise VisionError('VISION_FAILED',
                          f'{item.name}: 물건 점 {result.points} 개 < {vcfg.min_points}')
    if result.offset_mm > vcfg.max_offset_mm:
        raise VisionError('VISION_MISMATCH', f'{item.name}: 인지 위치와 {result.offset_mm:.0f} mm 차이 '
                                             f'(> {vcfg.max_offset_mm:.0f})')
    if result.yaw_diff_deg > vcfg.max_yaw_diff_deg:
        raise VisionError('VISION_MISMATCH', f'{item.name}: 인지 회전과 {result.yaw_diff_deg:.0f}° 차이 '
                                             f'(> {vcfg.max_yaw_diff_deg:.0f})')
    size_diff = max(abs(result.size_mm[0] - item.length_mm), abs(result.size_mm[1] - item.width_mm))
    if size_diff > vcfg.max_size_diff_mm:
        raise VisionError('VISION_MISMATCH',
                          f'{item.name}: 윤곽 {result.size_mm[0]:.0f} × {result.size_mm[1]:.0f} 가 '
                          f'{item.length_mm:.0f} × {item.width_mm:.0f} 와 {size_diff:.0f} mm 차이 '
                          f'(> {vcfg.max_size_diff_mm:.0f})')
