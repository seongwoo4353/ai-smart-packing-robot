"""두 카메라(손목 RealSense · 고정 C270)에서 사진을 1장씩 찍어 runs/camera_check/ 에 저장한다.

손목 RealSense 는 ROS 토픽이라 realsense2_camera 노드가 떠 있어야 한다.
  ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from agent.data_store import load_config        # noqa: E402
from agent.perception import Camera, save_frame  # noqa: E402

cfg = load_config()
out = ROOT / "runs" / "camera_check"
for name in ("fixed", "wrist"):
    cam = Camera(name, cfg["cameras"][name])
    img = cam.capture()
    p = save_frame(img, out, name)
    print(f"{name} ({cam.kind}): {p or '캡처 실패'}" + (f" {img.shape}" if img is not None else ""))
