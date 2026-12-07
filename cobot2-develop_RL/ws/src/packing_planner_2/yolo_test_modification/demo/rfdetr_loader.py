import numpy as np
from PIL import Image
from rfdetr import RFDETRSegNano
from robot_control.camera_scan import Detection


def load(path):
    model = RFDETRSegNano(pretrain_weights=str(path))

    def detect(bgr, min_confidence):
        d = model.predict(Image.fromarray(bgr[..., ::-1].copy()), threshold=min_confidence)
        if len(d) == 0:
            return []
        if d.mask is None:
            raise RuntimeError("마스크가 없음 (Seg 모델 필요)")
        h, w = bgr.shape[:2]
        names = d.data["class_name"]
        out = []
        for i in range(len(d)):
            x1, y1, x2, y2 = (float(v) for v in d.xyxy[i])
            box = (max(0., x1), max(0., y1), min(float(w), x2), min(float(h), y2))
            m = np.asarray(d.mask[i]).astype(bool)
            if m.any() and box[0] < box[2] and box[1] < box[3]:
                out.append(Detection(str(names[i]), float(d.confidence[i]), m, box))
        return out

    return detect
