"""관찰 자세 사진 1장 → 작업대 위 물건 위치 (BASE). ROS · YOLO 를 import 하지 않는다 (pytest 로 시험).

인지 파트 노드(/perception/objects)가 생기기 전까지 제어가 직접 쓰는 임시 인식 (pick_test -p source:=camera).
흐름 (pick_test.scan_with_camera 가 로봇 · 카메라 · YOLO 를 붙임)
  관찰 자세 (팀원 test/인식후집기 와 같은 자세: 홈 → J6 +180° → BASE +x 100 mm)
  → 컬러 · 깊이(컬러에 맞춘 것) · 내부값 + 찍은 순간 TCP 자세
  → YOLO 분할 (best.pt, 클래스 OREO_original · jelly_red · peppero_almond · pie)
  → "모든 물건이 화면 가장자리에 걸리지 않고 N 장 연속 같은 목록" 이면 그 장을 씀 (팀원 코드 방식)
  → 물건마다 measure_detection:
       1. 마스크를 몇 픽셀 안쪽으로 줄임 (경계의 튀는 깊이 제거)
       2. 마스크 안 깊이 픽셀 전부 → BASE 3D 점 (포인트클라우드, vision_refine.depth_to_base_points)
       3. 작업대보다 min_height 높은 점만 → 위에서 본 지도에서 가장 큰 덩어리 → cv2.minAreaRect
       4. 중심 (x, y) · 긴 변 방향 yaw · 윤곽 크기 · 윗면 높이(점 높이 90 백분위)
  → robot.yaml 크기와 비교해 다르면 집지 않음 (다른 물건과 겹쳐 잡힘 · 오검출)
  → ItemSpec (크기 · 높이는 robot.yaml, 중심 · yaw 는 측정)

집는 높이는 grasp_geometry 가 정한다: 손끝 = 작업대 + (높이 − 파지 깊이) → 물건 옆면 가운데쯤을 쥔다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from .perception_adapter import PerceptionConfig, PerceptionError, resolve_kind
from .task import ItemSpec
from .transforms import fold_parallel_wrist
from .vision_refine import (CameraIntrinsics, VisionConfig, VisionError, depth_to_base_points,
                            nearest_blob)


@dataclass(frozen=True)
class ScanConfig:
    """robot.yaml camera_scan."""
    conf_min: float
    edge_margin_px: int
    stable_frames: int
    mask_erode_px: int
    min_points: int
    size_tol_mm: float
    height_tol_mm: float

    @classmethod
    def from_config(cls, cfg: dict) -> 'ScanConfig':
        s = cfg['camera_scan']
        return cls(conf_min=float(s['conf_min']), edge_margin_px=int(s['edge_margin_px']),
                   stable_frames=int(s['stable_frames']), mask_erode_px=int(s['mask_erode_px']),
                   min_points=int(s['min_points']), size_tol_mm=float(s['size_tol_mm']),
                   height_tol_mm=float(s['height_tol_mm']))


@dataclass
class Detection:
    """YOLO 분할 결과 1개 (영상 크기 마스크)."""
    class_name: str
    confidence: float
    mask: np.ndarray                         # H × W bool
    bbox: tuple[float, float, float, float]  # x1, y1, x2, y2 (픽셀)


@dataclass(frozen=True)
class Measurement:
    """물건 1개를 잰 값 (BASE, mm · deg)."""
    center_mm: tuple[float, float]
    yaw_deg: float                           # 긴 변 방향 (−90°, 90°]
    size_mm: tuple[float, float]             # 위에서 본 윤곽 (긴 변, 짧은 변)
    top_z_mm: float
    points: int
    points_xyz: np.ndarray | None = field(default=None, repr=False, compare=False)  # RViz 용


@dataclass
class ScanObject:
    """화면 · RViz 에 보여 줄 물건 1개: 잰 값과 통과 여부."""
    label: str                               # 'OREO_original(0.93)'
    bbox: tuple[float, float, float, float]
    measurement: Measurement | None
    accepted: bool
    reason: str                              # 통과면 '', 아니면 제외 이유 (짧게)
    height_mm: float = 0.0                   # robot.yaml 높이 (RViz 상자 높이)


@dataclass
class ScanResult:
    items: list[ItemSpec] = field(default_factory=list)
    rejected: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)       # 물건별 측정값 (로그 · 사진용)
    objects: list[ScanObject] = field(default_factory=list)
    table_z_measured: float | None = None    # 물건 밖 깊이 점으로 잰 작업대 높이 (Hand-Eye 확인용)
    scene_points: np.ndarray | None = None   # 주변 장면 점 (RViz 회색, 듬성듬성)


# ---------------------------------------------------------------- YOLO 결과 → Detection
def detections_from_yolo(result, image_shape, conf_min: float) -> list[Detection]:
    """ultralytics 결과 1장 → Detection 목록. 마스크는 원본 크기 다각형(masks.xy)을 채워 만든다."""
    h, w = image_shape[:2]
    if result.masks is None:
        return []
    out = []
    for box, poly in zip(result.boxes, result.masks.xy):
        conf = float(box.conf[0])
        if conf < conf_min or poly is None or len(poly) < 3:
            continue
        mask = np.zeros((h, w), np.uint8)
        cv2.fillPoly(mask, [np.asarray(poly, dtype=np.int32)], 1)
        x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
        name = result.names[int(box.cls[0])]
        out.append(Detection(name, conf, mask.astype(bool), (x1, y1, x2, y2)))
    return out


def fully_visible(det: Detection, image_shape, margin_px: int) -> bool:
    """상자가 화면 가장자리에서 margin 만큼 떨어져 있어야 전체가 보인 것으로 본다."""
    h, w = image_shape[:2]
    x1, y1, x2, y2 = det.bbox
    return x1 > margin_px and y1 > margin_px and x2 < w - margin_px and y2 < h - margin_px


def frame_ready(dets: list[Detection], image_shape, margin_px: int) -> bool:
    return bool(dets) and all(fully_visible(d, image_shape, margin_px) for d in dets)


def frame_signature(dets: list[Detection]) -> tuple[str, ...]:
    """N 장 연속 같은지 비교할 값: 클래스 이름 목록."""
    return tuple(sorted(d.class_name for d in dets))


# ---------------------------------------------------------------- 물건 1개 재기
def measure_detection(det: Detection, depth_mm: np.ndarray, intr: CameraIntrinsics, tcp_posx,
                      vcfg: VisionConfig, scfg: ScanConfig) -> Measurement:
    """마스크 안 깊이 점 전부(포인트클라우드)로 중심 · yaw · 크기 · 윗면 높이. 못 재면 VisionError."""
    mask = det.mask.astype(np.uint8)
    if scfg.mask_erode_px > 0:
        k = 2 * scfg.mask_erode_px + 1
        mask = cv2.erode(mask, np.ones((k, k), np.uint8))
    masked = np.where(mask > 0, depth_mm, 0.0)
    points = depth_to_base_points(masked, intr, tcp_posx, vcfg)
    points = points[points[:, 2] > vcfg.table_z_mm + vcfg.min_height_mm]
    if len(points) < scfg.min_points:
        raise VisionError('VISION_FAILED',
                          f'{det.class_name}: 깊이 점 {len(points)} 개 < {scfg.min_points}')
    center = np.median(points[:, :2], axis=0)
    spread = float(np.max(np.hypot(points[:, 0] - center[0], points[:, 1] - center[1])))
    radius = spread + vcfg.grid_mm * 2
    cells, origin, blob = nearest_blob(points, tuple(center), radius, vcfg.grid_mm)
    (bx, by), (w, h), angle = cv2.minAreaRect(cells.astype(np.float32))
    corners = cv2.boxPoints(((bx, by), (w, h), angle))
    edge_a, edge_b = corners[1] - corners[0], corners[2] - corners[1]
    long_vec = edge_a if np.linalg.norm(edge_a) >= np.linalg.norm(edge_b) else edge_b
    g = vcfg.grid_mm
    return Measurement(
        center_mm=(float(origin[0] + (bx + 0.5) * g), float(origin[1] + (by + 0.5) * g)),
        yaw_deg=float(fold_parallel_wrist(math.degrees(math.atan2(long_vec[1], long_vec[0])))),
        size_mm=(float((max(w, h) + 1.0) * g), float((min(w, h) + 1.0) * g)),
        top_z_mm=float(np.percentile(blob[:, 2], 90)) if len(blob) else float('nan'),
        points=int(len(blob)),
        points_xyz=blob,
    )


def measure_table(dets: list[Detection], depth_mm: np.ndarray, intr: CameraIntrinsics, tcp_posx,
                  vcfg: VisionConfig, step: int = 4) -> tuple[float | None, np.ndarray]:
    """물건 마스크 밖 깊이 점으로 작업대 높이를 잰다 (설정 작업대 ± 80 mm 안 점의 중앙값).

    Hand-Eye · TCP 가 맞으면 robot.yaml table.z_mm 와 같아야 한다. 차이 = 카메라로 잰 높이의 오차.
    돌려주는 값: (작업대 z 또는 None, 듬성듬성 뽑은 장면 점)
    """
    outside = np.ones(depth_mm.shape, bool)
    for det in dets:
        outside &= ~det.mask
    sparse = np.zeros_like(depth_mm)
    sparse[::step, ::step] = np.where(outside[::step, ::step], depth_mm[::step, ::step], 0.0)
    scene = depth_to_base_points(sparse, intr, tcp_posx, vcfg)
    near = scene[np.abs(scene[:, 2] - vcfg.table_z_mm) < 80.0]
    table = float(np.median(near[:, 2])) if len(near) > 100 else None
    return table, scene


# ---------------------------------------------------------------- 장면 전체
def scan_items(dets: list[Detection], depth_mm: np.ndarray, intr: CameraIntrinsics, tcp_posx,
               cfg: dict) -> ScanResult:
    """Detection 목록 → ItemSpec 목록. 모르는 클래스 · 크기가 다른 것 · 못 잰 것은 rejected."""
    vcfg, scfg = VisionConfig.from_config(cfg), ScanConfig.from_config(cfg)
    pcfg = PerceptionConfig.from_config(cfg)
    result = ScanResult()
    result.table_z_measured, result.scene_points = measure_table(dets, depth_mm, intr, tcp_posx,
                                                                 vcfg)
    if result.table_z_measured is not None:
        diff = result.table_z_measured - vcfg.table_z_mm
        note = (f'작업대 높이: 카메라로 잰 값 {result.table_z_measured:.1f} · 설정 '
                f'{vcfg.table_z_mm:.1f} → 차이 {diff:+.1f} mm')
        if abs(diff) > 5.0:
            note += (f'  ⚠ 5 mm 넘음: Hand-Eye · TCP 확인. 임시로 robot.yaml '
                     f'vision.z_correction_mm 에 {-diff:+.1f} 넣으면 맞춤')
        result.notes.append(note)
    counts: dict[str, int] = {}
    for det in sorted(dets, key=lambda d: -d.confidence):
        label = f'{det.class_name}({det.confidence:.2f})'
        try:
            kind, product_id = resolve_kind('', det.class_name, pcfg)
            m = measure_detection(det, depth_mm, intr, tcp_posx, vcfg, scfg)
        except (PerceptionError, VisionError) as e:
            result.rejected.append(f'{label}: {e}')
            reason = '모르는 물건' if isinstance(e, PerceptionError) else '깊이 점 부족'
            result.objects.append(ScanObject(label, det.bbox, None, False, reason))
            continue
        raw = cfg['items'][kind]
        measured_h = m.top_z_mm - vcfg.table_z_mm
        pose = ''
        size = raw['size_mm']
        if 'pose_profiles' in raw:
            from .pose_trials import measured_pose

            try:
                pose = measured_pose(raw, m.size_mm, measured_h, scfg.size_tol_mm, scfg.height_tol_mm)
            except VisionError as error:
                result.rejected.append(f'{label}: {error}')
                result.objects.append(ScanObject(label, det.bbox, m, False, '자세 불일치'))
                continue
            size = raw['pose_profiles'][pose]['size_mm']
        length, width, height = (float(v) for v in size)
        size_diff = max(abs(m.size_mm[0] - length), abs(m.size_mm[1] - width))
        cx, cy = m.center_mm
        src = raw.get('size_source', 'robot.yaml')   # 인지 노드는 DB 크기를 넣으면 'DB'
        note = (f'{label}: 중심 ({cx:.1f}, {cy:.1f}) · yaw {m.yaw_deg:.1f}° · '
                f'윤곽 {m.size_mm[0]:.0f}×{m.size_mm[1]:.0f} ({src} {length:.0f}×{width:.0f}) · '
                f'높이 {measured_h:.0f} ({height:.0f}) · 점 {m.points}')
        if pose:
            note += f' · 파지 자세 {pose}'
        result.notes.append(note)
        if size_diff > scfg.size_tol_mm:
            result.rejected.append(f'{note} → 크기 {size_diff:.0f} mm 차이 '
                                   f'(> {scfg.size_tol_mm:.0f}), 겹쳐 잡혔거나 오검출')
            result.objects.append(ScanObject(label, det.bbox, m, False,
                                             f'크기 {size_diff:.0f}mm 차이', height))
            continue
        if abs(measured_h - height) > scfg.height_tol_mm:
            result.rejected.append(f'{note} → 높이 차이 큼 (세워져 있거나 위에 다른 물건)')
            result.objects.append(ScanObject(label, det.bbox, m, False,
                                             f'높이 {measured_h:.0f}/{height:.0f}mm', height))
            continue
        result.objects.append(ScanObject(label, det.bbox, m, True, '', height))
        counts[kind] = counts.get(kind, 0) + 1
        result.items.append(ItemSpec(
            name=f'{kind}_{counts[kind]}', product_id=product_id, size_mm=(length, width, height),
            center_mm=m.center_mm, yaw_deg=m.yaw_deg,
            grip_force_n=float(raw.get('grip_force_n', 0.0)), kind=kind, grasp_pose=pose))
    return result


def draw_scan(color_bgr: np.ndarray, dets: list[Detection], result: ScanResult) -> np.ndarray:
    """확인용 화면: 마스크 윤곽 · 바운딩박스 · 이름 · 잰 값. 통과 = 초록, 제외 = 빨강."""
    view = color_bgr.copy()
    by_label = {o.label: o for o in result.objects}
    for det in dets:
        obj = by_label.get(f'{det.class_name}({det.confidence:.2f})')
        ok = obj is not None and obj.accepted
        color = (0, 200, 0) if ok else (0, 0, 255)
        contours, _ = cv2.findContours(det.mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(view, contours, -1, color, 2)
        x1, y1, x2, y2 = (int(v) for v in det.bbox)
        cv2.rectangle(view, (x1, y1), (x2, y2), color, 1)
        lines = [f'{det.class_name} {det.confidence:.2f}']
        if obj is not None and obj.measurement is not None:
            m = obj.measurement
            lines.append(f'{m.size_mm[0]:.0f}x{m.size_mm[1]:.0f}mm yaw {m.yaw_deg:.0f}')
        if obj is not None:
            lines.append('OK' if ok else f'X {obj.reason}')
        for k, text in enumerate(lines):
            y = max(18, y1 - 6 - 18 * (len(lines) - 1 - k))
            cv2.putText(view, _ascii(text), (x1, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    head = f'items {len(result.items)} / rejected {len(result.rejected)}'
    if result.table_z_measured is not None:
        head += f' / table z {result.table_z_measured:.1f}'
    cv2.putText(view, head, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return view


def _ascii(text: str) -> str:
    """OpenCV putText 는 한글을 못 그리므로 영문 · 숫자만 남김."""
    swaps = {'크기': 'size', '높이': 'h', '차이': 'diff', '모르는 물건': 'unknown',
             '깊이 점 부족': 'no depth'}
    for k, v in swaps.items():
        text = text.replace(k, v)
    return ''.join(ch if ord(ch) < 128 else '?' for ch in text)
