"""인식 결과 보여 주기 (화면 · 기록용, 제어에는 쓰지 않음).

overlay  손목 카메라 영상 위에 검출(마스크 · 상자 · 이름 · 점수 · 뺀 이유)을 그려 JPEG 로
cloud    깊이 영상 → BASE 좌표 포인트클라우드 (색 · 검출 번호), 줄여서 작은 바이너리(base64)로
노드(ros/node.py)는 검출 스레드에서 이것을 만들어 /looping/vision/image/compressed · /looping/vision/cloud 로 보낸다.
"""
