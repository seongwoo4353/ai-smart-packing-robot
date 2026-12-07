from ultralytics import YOLO

model = YOLO("best.pt")
model.predict(source=0, show=True, conf=0.5)   # 1 → 3단계에서 찾은 번호로 바꾸기
