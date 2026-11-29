"""
RealSense 카메라 + 내가 학습한 YOLO segmentation 모델(best.pt) 실시간 테스트

설치 (로봇 PC 터미널에서 한 번만):
    pip install ultralytics pyrealsense2 opencv-python

실행:
    python3 realsense_yolo_test.py --model best.pt

키보드:
    q : 종료
    s : 지금 화면 사진 저장 (못 맞힌 장면을 모아서 나중에 추가 학습용으로 쓰기!)
    c : 결과 그림 위 정보 표시 켜기/끄기
"""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="best.pt", help="학습한 모델 파일 경로")
    ap.add_argument("--conf", type=float, default=0.5, help="이 확신도 이상만 표시 (0~1)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--save_dir", default="captures", help="s 키로 저장할 폴더")
    args = ap.parse_args()

    model = YOLO(args.model)
    print("모델이 아는 상품:", model.names)

    # ── RealSense 켜기: 컬러 + 뎁스(거리) ──
    pipeline = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, 30)
    pipeline.start(cfg)
    align = rs.align(rs.stream.color)   # 뎁스 픽셀을 컬러 픽셀 위치에 맞춰 줌

    save_dir = Path(args.save_dir)
    save_dir.mkdir(exist_ok=True)
    show_info = True
    prev = time.time()

    print("시작! 창을 클릭한 뒤 q=종료, s=사진 저장, c=정보 표시 켜기/끄기")
    try:
        while True:
            frames = align.process(pipeline.wait_for_frames())
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue

            color = np.asanyarray(color_frame.get_data())
            depth = np.asanyarray(depth_frame.get_data())          # 단위: 대부분 mm
            depth_scale = depth_frame.get_units() * 1000            # 원시값 → mm 변환 배율

            # ── YOLO 인식 ──
            r = model(color, conf=args.conf, verbose=False)[0]
            view = r.plot()   # 마스크 + 이름 + 확신도가 그려진 그림

            # ── 물체마다 중심, 크기(픽셀), 각도, 카메라까지 거리 계산 ──
            if show_info and r.masks is not None:
                for i, poly in enumerate(r.masks.xy):
                    if len(poly) < 3:
                        continue
                    name = r.names[int(r.boxes.cls[i])]
                    (cx, cy), (w, h), angle = cv2.minAreaRect(poly.astype(np.float32))

                    # 마스크 안쪽 픽셀들의 거리 중앙값 (구멍/잡음에 강함)
                    mask = np.zeros(depth.shape, np.uint8)
                    cv2.fillPoly(mask, [poly.astype(np.int32)], 1)
                    d = depth[(mask == 1) & (depth > 0)]
                    dist_mm = float(np.median(d)) * depth_scale if d.size else 0.0

                    # 회전된 네모와 중심점 그리기
                    box = cv2.boxPoints(((cx, cy), (w, h), angle)).astype(np.int32)
                    cv2.drawContours(view, [box], 0, (0, 255, 255), 2)
                    cv2.circle(view, (int(cx), int(cy)), 5, (0, 0, 255), -1)
                    text = f"{name} {int(w)}x{int(h)}px {angle:.0f}deg {dist_mm/10:.1f}cm"
                    cv2.putText(view, text, (int(cx) - 80, int(cy) + 25),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

            # 초당 프레임 수 표시
            now = time.time()
            fps = 1.0 / max(now - prev, 1e-6)
            prev = now
            cv2.putText(view, f"FPS {fps:.1f}  found {len(r.boxes)}", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            cv2.imshow("YOLO seg test (q=quit, s=save, c=info)", view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("s"):
                stamp = time.strftime("%Y%m%d_%H%M%S")
                cv2.imwrite(str(save_dir / f"{stamp}.jpg"), color)          # 원본 (추가 학습용)
                cv2.imwrite(str(save_dir / f"{stamp}_result.jpg"), view)    # 결과 그림 (확인용)
                print(f"저장: {save_dir / stamp}.jpg")
            if key == ord("c"):
                show_info = not show_info
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
