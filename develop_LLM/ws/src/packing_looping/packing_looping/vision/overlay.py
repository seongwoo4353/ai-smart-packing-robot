"""검출 결과를 영상 위에 그린다. raw = hw.camera_scan.Detection 목록 (마스크 · bbox · 이름 · 점수)."""
from __future__ import annotations

import cv2
import numpy as np

PALETTE = [(80, 200, 80), (255, 160, 60), (60, 200, 255), (200, 90, 255), (40, 220, 200), (255, 90, 160)]


def status_of(det, shape, conf_min: float, edge_px: int) -> tuple[bool, str]:
    """노드가 추적에 넣는지 (observe.to_pack_detections 와 같은 앞 단계 기준) · 이유."""
    if det.confidence < conf_min:
        return False, "점수 낮음"
    x1, y1, x2, y2 = det.bbox
    h, w = shape[:2]
    if x1 < edge_px or y1 < edge_px or x2 > w - edge_px or y2 > h - edge_px:
        return False, "가장자리"
    return True, "인식"


WHY_EN = {"점수 낮음": "LOW SCORE", "가장자리": "EDGE"}


def draw(bgr: np.ndarray, raw: list, conf_min: float = 0.6, edge_px: int = 10, alias: dict | None = None,
         header: str = "") -> np.ndarray:
    img = bgr.copy()
    tint = img.copy()
    for i, d in enumerate(raw):
        ok, why = status_of(d, img.shape, conf_min, edge_px)
        col = PALETTE[i % len(PALETTE)] if ok else (60, 60, 230)
        if getattr(d, "mask", None) is not None and d.mask.shape[:2] == img.shape[:2]:
            tint[d.mask.astype(bool)] = col
        x1, y1, x2, y2 = (int(round(v)) for v in d.bbox)
        cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
        name = (alias or {}).get(d.class_name, d.class_name)
        if not name.isascii():                                    # 한글 별칭(다이제)은 cv2 가 ??? 로 그림 → 모델 클래스 이름(Diget)
            name = d.class_name
        label = f"{name} {d.confidence:.2f}" + ("" if ok else f" x {WHY_EN.get(why, why)}")   # cv2 는 한글을 못 그림
        _text(img, label, (x1, max(16, y1 - 6)), col)
    img = cv2.addWeighted(tint, 0.35, img, 0.65, 0.0)
    if header:
        _text(img, header, (8, img.shape[0] - 10), (240, 240, 240))
    return img


def _text(img, s: str, org, col) -> None:
    """한글은 cv2 기본 글꼴이 못 그림 → 영문만 쓰는 곳은 그대로, 한글이 있으면 ? 로 (이름은 대개 영문)."""
    s = "".join(c if ord(c) < 128 else "?" for c in s)
    (w, h), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
    x, y = org
    x = max(0, min(x, img.shape[1] - w - 6))                 # 오른쪽 끝에서 잘리지 않게
    cv2.rectangle(img, (x, y - h - 4), (x + w + 4, y + 3), (20, 20, 20), -1)
    cv2.putText(img, s, (x + 2, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)


def encode_jpeg(bgr: np.ndarray, max_w: int = 640, quality: int = 70) -> bytes:
    h, w = bgr.shape[:2]
    if w > max_w:
        bgr = cv2.resize(bgr, (max_w, int(h * max_w / w)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("JPEG 인코딩 실패")
    return buf.tobytes()
