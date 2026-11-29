"""카메라 (손목 RealSense · 고정 C270) 와 물체 인식기.

결정사항: 카메라는 객체 인식만 하고 물성(크기 · 온도)은 DB 에서 가져온다.
인식기는 YOLO(4종 학습 중)가 완성되면 detector.kind=yolo 로 바꾼다. 그전에는 mock(장면 파일) 사용.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np


# ============================================================================ 카메라
class Camera:
    """kind: v4l(cv2 장치) · ros(이미지 토픽 1장) · file(이미지 파일) · none."""

    def __init__(self, name: str, cfg: dict):
        self.name = name
        self.cfg = cfg or {"kind": "none"}
        self.kind = self.cfg.get("kind", "none")

    def capture(self) -> np.ndarray | None:
        try:
            if self.kind == "v4l":
                return self._v4l()
            if self.kind == "ros":
                return self._ros()
            if self.kind == "file":
                import cv2
                return cv2.imread(self.cfg["path"])
        except Exception as e:   # 카메라가 없어도 계획 시험은 계속한다
            print(f"[camera:{self.name}] 캡처 실패: {e}")
        return None

    def _v4l(self):
        import cv2
        cap = cv2.VideoCapture(self.cfg.get("device", 0), cv2.CAP_V4L2)
        try:
            if self.cfg.get("width"):
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg["width"])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg["height"])
            frame = None
            for _ in range(8):           # 자동 노출이 잡히도록 몇 장 버림
                ok, f = cap.read()
                if ok:
                    frame = f
            return frame
        finally:
            cap.release()

    def _ros(self, timeout_s: float = 3.0):
        import rclpy
        from cv_bridge import CvBridge
        from sensor_msgs.msg import Image
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node(f"pack_agent_cam_{self.name}")
        box: dict = {}
        node.create_subscription(Image, self.cfg["color_topic"],
                                 lambda m: box.setdefault("img", CvBridge().imgmsg_to_cv2(m, "bgr8")), 1)
        t0 = time.time()
        while "img" not in box and time.time() - t0 < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        return box.get("img")


def save_frame(img: np.ndarray | None, out_dir: Path, tag: str) -> str:
    if img is None:
        return ""
    import cv2
    out_dir.mkdir(parents=True, exist_ok=True)
    p = out_dir / f"{tag}.jpg"
    cv2.imwrite(str(p), img)
    return str(p)


# ============================================================================ 인식기
class Detector:
    def __init__(self, cfg: dict, scene: dict | None = None):
        self.cfg = cfg
        self.kind = cfg.get("kind", "mock")
        self.class_map: dict[str, str] = cfg.get("class_map", {})
        self.default_up: dict[str, str] = cfg.get("default_up_axis", {})
        self.scene = scene or {}
        self._model = None

    def to_product(self, cls: str) -> str:
        return self.class_map.get(cls, cls)

    def detect(self, img: np.ndarray | None, camera: str) -> list[dict]:
        """반환: [{class, product_id, conf, bbox_xyxy, up_axis}]"""
        if self.kind == "mock":
            raw = self.scene.get(f"{camera}_camera", [])
        else:
            raw = self._yolo(img)
        out = []
        for d in raw:
            pid = self.to_product(d["class"])
            out.append({**d, "product_id": pid,
                        "up_axis": d.get("up_axis") or self.default_up.get(pid, "depth")})
        return out

    def _yolo(self, img) -> list[dict]:
        if img is None:
            return []
        if self._model is None:
            from ultralytics import YOLO   # 학습 모델 완성 후 사용: pip install ultralytics
            self._model = YOLO(self.cfg["yolo_model"])
        res = self._model(img, conf=float(self.cfg.get("conf", 0.5)), verbose=False)[0]
        names = res.names
        return [{"class": names[int(b.cls)], "conf": float(b.conf), "bbox_xyxy": [float(v) for v in b.xyxy[0]]}
                for b in res.boxes]


def load_scene(path: str | Path | None) -> dict:
    if not path:
        return {}
    return json.loads(Path(path).read_text(encoding="utf-8"))
