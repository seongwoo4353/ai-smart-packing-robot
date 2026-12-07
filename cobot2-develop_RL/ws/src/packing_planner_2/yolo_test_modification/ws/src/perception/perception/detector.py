"""Detector backend boundary for the RGB-D perception node."""
from importlib import import_module
from math import isfinite
from pathlib import Path


def load_detector(cfg, factory_ref="", checkpoint=""):
    """Return a callable accepting (BGR image, minimum confidence)."""
    from robot_control.camera_scan import Detection, detections_from_yolo, ignore_zones

    if not factory_ref:
        if Path(checkpoint).suffix.lower() == ".pth":
            raise ValueError("a .pth checkpoint requires detector_factory=module:function")
        from robot_control.scan_runner import load_yolo, yolo_kwargs

        model = load_yolo(cfg)

        def detect_yolo(color, confidence):
            result = model(color, conf=confidence, verbose=False, **yolo_kwargs())[0]
            return detections_from_yolo(result, color.shape, confidence, ignore_zones(cfg))

        return detect_yolo

    module, sep, function = factory_ref.partition(":")
    if not sep or not module or not function:
        raise ValueError("detector_factory must be module:function")
    if not checkpoint:
        raise ValueError("model_path is required for detector_factory")
    path = Path(checkpoint).expanduser()
    if not path.is_file():
        raise FileNotFoundError(path)
    backend = getattr(import_module(module), function)(path)
    if not callable(backend):
        raise TypeError("detector factory must return a callable")

    def detect(color, confidence):
        height, width = color.shape[:2]
        detections = []
        for detection in backend(color, confidence):
            if not isinstance(detection, Detection):
                raise TypeError("detector must return camera_scan.Detection records")
            if not detection.class_name or not isfinite(detection.confidence):
                raise ValueError("detector returned a missing label or invalid confidence")
            if detection.confidence < confidence:
                continue
            mask = detection.mask
            if mask.shape != (height, width) or mask.dtype.kind != "b" or not mask.any():
                raise ValueError("detector must return a nonempty boolean mask in the input image frame")
            x1, y1, x2, y2 = detection.bbox
            if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
                raise ValueError("detector must return XYXY bounds in input-image pixels")
            detections.append(detection)
        return detections

    return detect
