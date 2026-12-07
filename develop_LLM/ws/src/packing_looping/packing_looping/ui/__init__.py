"""packing_looping 화면: 노드와는 ROS 토픽으로만 이야기한다 (/looping/*, /alert, /voice/command).

payload.py  노드가 화면용으로 보내는 메시지 만들기 (/looping/info · /looping/preview). ROS · FastAPI 없음
view.py     받은 메시지를 화면 상태로 접기 + 화면 소식(seq) 쌓기. ROS · FastAPI 없음
server.py   FastAPI + rclpy 다리 노드 (ros2 run packing_looping ui)
web/        화면 (index.html · app.js · style.css)
"""
