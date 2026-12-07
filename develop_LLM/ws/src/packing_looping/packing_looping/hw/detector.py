"""물건 분할 모델 불러오기 · 실행. YOLO(ultralytics, .pt) 와 RF-DETR 분할(rfdetr, .pth) 둘 다 Detection 목록으로 돌려준다.

2026-11-30: 인지 파트 새 모델 checkpoint_best_total.pth = RFDETRSegNano (rfdetr 1.12.1, 8 클래스:
  Diget · OREO_original · chocob · chocopick · chocoss · jelly_red · peppero_almond · pie).
  ultralytics 로는 못 읽는다 → 파일 끝이 .pth 면 이 파일의 RfDetrModel 로 읽는다.
  필요: ~/.venvs/yolo/bin/pip install rfdetr==1.12.1 (torch 는 그대로, transformers · supervision 등만 추가)
"""
from __future__ import annotations

import os
from typing import Callable

import cv2
import numpy as np

from .camera_scan import Detection, detections_from_yolo
from .vision_refine import VisionError

RFDETR_SUFFIXES = ('.pth',)


def load_model(path: str, log: Callable[[str], None] = print):
    """파일 끝으로 고른다: .pth = RF-DETR, 그 밖 = YOLO."""
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        raise VisionError('VISION_FAILED', f'모델 파일 없음: {path} (launch model_path:=<전체 경로>)')
    if path.endswith(RFDETR_SUFFIXES):
        return RfDetrModel(path, log)
    try:
        from ultralytics import YOLO
    except ImportError as e:
        raise VisionError('VISION_FAILED', 'ultralytics 가 없음 → ~/.venvs/yolo/bin/python 으로 실행하세요') from e
    return YOLO(path)


def detect(model, color_bgr: np.ndarray, conf_min: float) -> list[Detection]:
    """모델 종류와 상관없이 사진 1장 → Detection 목록."""
    if hasattr(model, 'detect'):
        return model.detect(color_bgr, conf_min)
    result = model(color_bgr, conf=conf_min, verbose=False)[0]
    return detections_from_yolo(result, color_bgr.shape, conf_min)


class RfDetrModel:
    """rfdetr 분할 모델. 체크포인트의 model_name · model_config · class_names 로 같은 모델을 만든다."""

    def __init__(self, path: str, log: Callable[[str], None] = print):
        try:
            import rfdetr
            import torch
        except ImportError as e:
            raise VisionError('VISION_FAILED', 'rfdetr 가 없음 → ~/.venvs/yolo/bin/pip install rfdetr==1.12.1'
                              ) from e
        ck = torch.load(path, map_location='cpu', weights_only=True)
        name = str(ck.get('model_name') or 'RFDETRSegNano')
        cls = getattr(rfdetr, name, None)
        if cls is None:
            raise VisionError('VISION_FAILED', f'rfdetr {getattr(rfdetr, "__version__", "?")} 에 {name} 없음 (체크포인트 rfdetr '
                                               f"{ck.get('rfdetr_version')})")
        mc = ck.get('model_config') or {}
        self.class_names = list((ck.get('args') or {}).get('class_names') or [])
        kwargs = {'pretrain_weights': path}
        if mc.get('num_classes'):
            kwargs['num_classes'] = int(mc['num_classes'])     # 안 주면 머리를 새로 만들어 버림
        if mc.get('resolution'):
            kwargs['resolution'] = int(mc['resolution'])
        self.model = cls(**kwargs)
        own = getattr(self.model, 'class_names', None)
        self.id_to_name = dict(own) if isinstance(own, dict) else {}
        log(f'RF-DETR {name} 불러옴 (클래스 {self.class_names}, 해상도 {mc.get("resolution")})')

    def name_of(self, class_id: int) -> str:
        if class_id in self.id_to_name:
            return str(self.id_to_name[class_id])
        if 0 <= class_id < len(self.class_names):
            return self.class_names[class_id]
        return f'class_{class_id}'

    def detect(self, color_bgr: np.ndarray, conf_min: float) -> list[Detection]:
        rgb = np.ascontiguousarray(color_bgr[:, :, ::-1])
        result = self.model.predict(rgb, threshold=conf_min)
        return detections_from_supervision(result, color_bgr.shape, conf_min, self.name_of)


def detections_from_supervision(result, image_shape, conf_min: float,
                                name_of: Callable[[int], str]) -> list[Detection]:
    """supervision.Detections (xyxy · confidence · class_id · mask) → Detection 목록. 마스크는 원본 크기로 맞춘다."""
    h, w = image_shape[:2]
    masks = getattr(result, 'mask', None)
    if masks is None or len(result.xyxy) == 0:
        return []
    out = []
    for box, conf, cid, mask in zip(result.xyxy, result.confidence, result.class_id, masks):
        conf = float(conf)
        if conf < conf_min:
            continue
        mask = np.asarray(mask, dtype=bool)
        if mask.shape != (h, w):
            mask = cv2.resize(mask.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
        if not mask.any():
            continue
        x1, y1, x2, y2 = (float(v) for v in box)
        out.append(Detection(name_of(int(cid)), conf, mask, (x1, y1, x2, y2)))
    return out
