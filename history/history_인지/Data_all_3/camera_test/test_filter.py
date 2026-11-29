import cv2
from ultralytics import YOLO

model = YOLO("best.pt")      # best.pt 위치가 다르면 전체 경로로
CAMERA = 0                   # find_camera.py로 찾은 RealSense 번호

# ── 필터 설정 (테스트하면서 숫자 조정) ──
CLASS_CONF = {"OREO_original": 0.85}   # 헛것을 자주 보는 상품은 기준을 높게
CLASS_CONF = {"pie": 0.99}
DEFAULT_CONF = 0.5                      # 나머지 상품 기준
ROI = (100, 80, 540, 420)               # 작업대 영역 (왼쪽위x, 왼쪽위y, 오른쪽아래x, 오른쪽아래y)
MAX_AREA = 0.25                         # 화면의 25%보다 크게 잡히면 무시

def filter_ids(r):
    h, w = r.orig_shape
    keep = []
    for i in range(len(r.boxes)):
        name = r.names[int(r.boxes.cls[i])]
        conf = float(r.boxes.conf[i])
        x1, y1, x2, y2 = r.boxes.xyxy[i].tolist()
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        if conf < CLASS_CONF.get(name, DEFAULT_CONF):
            continue
        if not (ROI[0] <= cx <= ROI[2] and ROI[1] <= cy <= ROI[3]):
            continue
        if (x2 - x1) * (y2 - y1) > MAX_AREA * w * h:
            continue
        keep.append(i)
    return keep

for r in model.predict(source=CAMERA, stream=True, conf=0.25, verbose=False):
    ids = filter_ids(r)
    view = r[ids].plot() if ids else r.orig_img.copy()
    cv2.rectangle(view, ROI[:2], ROI[2:], (0, 255, 0), 2)   # 작업 영역을 초록 네모로 표시
    cv2.imshow("filtered (q = quit)", view)
    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cv2.destroyAllWindows()
