"""시뮬 손목 RealSense(wrist_rgbd) 로 물건을 잰다. 계산은 실물 robot_control.camera_scan 을 그대로 쓴다.

실물 흐름 (robot_control/camera_scan.py):  YOLO 마스크 → 마스크 안 깊이 점 → BASE 점 → minAreaRect
시뮬 흐름 (이 파일):                        분할 렌더링 마스크 (+ 경계 흔들기) → 같은 measure_detection

카메라 자세는 시뮬에서 정확히 안다. 그래서 measure_detection 에 tcp_posx = 0 (단위 행렬) 과
tcp_to_camera = BASE→카메라 변환을 넣어 Hand-Eye 보정 오차 없이 계산한다 (실물 오차는 잡음으로 흉내).
깊이 렌더링은 MUJOCO_GL=egl (화면 없음) 이 필요하다.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import mujoco
import numpy as np

from robot_control.camera_scan import Detection, Measurement, ScanConfig, measure_detection
from robot_control.vision_refine import CameraIntrinsics, VisionConfig, VisionError

from .environment import TABLE_Z

CAMERA = "wrist_rgbd"
REAL_WIDTH_PX = 1280                         # 실물 D435i 컬러 (fx 909, robot.yaml camera_scan)
MJ_TO_OPTICAL = np.diag([1.0, -1.0, -1.0])   # MuJoCo 카메라(−z 를 봄, y 위) → 광학 좌표(z 앞, y 아래)


@dataclass(frozen=True)
class CameraNoise:
    """[추정] 실물 오차 흉내. 0 이면 잡음 없음."""

    depth_sigma_mm_at_400: float = 2.0   # D435 깊이 잡음, 거리 제곱에 비례
    mask_jitter_px: int = 2              # YOLO 마스크 경계 오차: −n ~ +n 픽셀 줄이기 · 늘리기
    min_depth_mm: float = 170.0          # D435 최소 측정 거리. 이보다 가까운 픽셀은 깊이 0 (못 잼)


NO_NOISE = CameraNoise(0.0, 0, 0.0)


class SimRealSense:
    def __init__(self, model: mujoco.MjModel, width: int = 640, height: int = 360):
        self.model, self.width, self.height = model, width, height
        self._renderer = mujoco.Renderer(model, height, width)
        self._camera = model.camera(CAMERA).id
        self.intrinsics = _intrinsics(model.cam_fovy[self._camera], width, height)
        self._scan = _scan_config(width)

    def measure(self, data: mujoco.MjData, item_geoms: set[int], rng: np.random.Generator,
                noise: CameraNoise = NO_NOISE, camera_offset: np.ndarray | None = None) -> Measurement | None:
        """물건 하나를 잰다. 화면에 없거나 점이 모자라면 None (실물 VISION_FAILED 와 같음).

        camera_offset: 계산에 쓰는 카메라 자세의 오차 (4×4, mm). Hand-Eye 보정 오차 흉내. 에피소드마다 고정.
        """
        depth_mm, segment = self.capture(data)
        mask = np.isin(segment, list(item_geoms))
        if not mask.any():
            return None
        mask = _jitter_mask(mask, noise.mask_jitter_px, rng)
        if not mask.any():                     # 작게 보이던 물건이 마스크 줄이기로 사라짐
            return None
        depth_mm = np.where(depth_mm >= noise.min_depth_mm, depth_mm, 0.0)
        depth_mm = _add_depth_noise(depth_mm, noise.depth_sigma_mm_at_400, rng)
        detection = Detection("sim", 1.0, mask, _bbox(mask))
        try:
            return measure_detection(detection, depth_mm, self.intrinsics, [0.0] * 6,
                                     self._vision_config(data, camera_offset), self._scan)
        except VisionError:
            return None

    def capture(self, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
        """깊이(mm, 광학 축 거리) 와 픽셀별 geom id (배경 −1)."""
        self._renderer.update_scene(data, camera=self._camera)
        self._renderer.enable_depth_rendering()
        depth_m = self._renderer.render().copy()
        self._renderer.disable_depth_rendering()
        self._renderer.enable_segmentation_rendering()
        segment = self._renderer.render()[:, :, 0].copy()
        self._renderer.disable_segmentation_rendering()
        return depth_m * 1000.0, segment

    def close(self) -> None:
        self._renderer.close()

    def _vision_config(self, data: mujoco.MjData, camera_offset: np.ndarray | None) -> VisionConfig:
        base_to_camera = self._base_to_camera_mm(data)
        if camera_offset is not None:
            base_to_camera = base_to_camera @ camera_offset
        return VisionConfig(grid_mm=2.0, min_height_mm=6.0, search_margin_mm=40.0, min_points=150,
                            max_offset_mm=30.0, max_yaw_diff_deg=20.0, max_size_diff_mm=25.0,
                            camera_above_table_mm=330.0, min_camera_to_top_mm=180.0, depth_unit_mm=1.0,
                            table_z_mm=TABLE_Z * 1000.0, tcp_to_camera=base_to_camera)

    def _base_to_camera_mm(self, data: mujoco.MjData) -> np.ndarray:
        transform = np.eye(4)
        transform[:3, :3] = data.cam_xmat[self._camera].reshape(3, 3) @ MJ_TO_OPTICAL
        transform[:3, 3] = data.cam_xpos[self._camera] * 1000.0
        return transform


def random_camera_offset(rng: np.random.Generator, shift_mm: float, turn_deg: float) -> np.ndarray:
    """Hand-Eye 보정 오차 흉내: 카메라 위치 ±shift_mm, 각 축 회전 ±turn_deg (균등 분포)."""
    angles = np.radians(rng.uniform(-turn_deg, turn_deg, 3))
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, angles / (np.linalg.norm(angles) or 1.0), float(np.linalg.norm(angles)))
    offset = np.eye(4)
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, quat)
    offset[:3, :3] = rotation.reshape(3, 3)
    offset[:3, 3] = rng.uniform(-shift_mm, shift_mm, 3)
    return offset


def _intrinsics(fovy_deg: float, width: int, height: int) -> CameraIntrinsics:
    focal = (height / 2) / math.tan(math.radians(fovy_deg) / 2)
    return CameraIntrinsics(fx=focal, fy=focal, ppx=width / 2, ppy=height / 2)


def _scan_config(width: int) -> ScanConfig:
    """robot.yaml camera_scan 값. 마스크 줄이기 · 최소 점 수는 해상도 비율로 줄인다."""
    ratio = width / REAL_WIDTH_PX
    return ScanConfig(conf_min=0.6, edge_margin_px=10, stable_frames=1,
                      mask_erode_px=max(1, round(3 * ratio)), min_points=max(30, round(200 * ratio ** 2)),
                      size_tol_mm=30.0, height_tol_mm=20.0)


def _jitter_mask(mask: np.ndarray, max_px: int, rng: np.random.Generator) -> np.ndarray:
    shift = int(rng.integers(-max_px, max_px + 1)) if max_px else 0
    if shift == 0:
        return mask
    kernel = np.ones((2 * abs(shift) + 1,) * 2, np.uint8)
    change = cv2.dilate if shift > 0 else cv2.erode
    return change(mask.astype(np.uint8), kernel).astype(bool)


def _add_depth_noise(depth_mm: np.ndarray, sigma_at_400: float, rng: np.random.Generator) -> np.ndarray:
    if sigma_at_400 <= 0:
        return depth_mm
    sigma = sigma_at_400 * (depth_mm / 400.0) ** 2
    return np.where(depth_mm > 0, depth_mm + rng.normal(0.0, 1.0, depth_mm.shape) * sigma, 0.0)


def _bbox(mask: np.ndarray) -> tuple[float, float, float, float]:
    rows, cols = np.nonzero(mask)
    return float(cols.min()), float(rows.min()), float(cols.max()), float(rows.max())
