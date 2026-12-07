"""손목 RealSense 깊이 영상 받기 (ROS). 계산은 vision_refine.py 가 한다.

토픽 (robot.yaml vision, 팀 ws/src/test/common/realsense.py 와 같은 이름)
  depth_topic : /camera/aligned_depth_to_color/image_raw  (16UC1 mm 또는 32FC1 m)
  info_topic  : /camera/color/camera_info                  (깊이를 컬러에 맞춘 영상이므로 컬러 내부값)

pick_test 노드는 두산 API 와 같은 노드를 한 스레드에서 쓴다.
DSR_ROBOT2 가 서비스를 부를 때마다 spin 하므로 그때도 최신 영상이 저장되고,
capture() 는 로봇이 멈춘 뒤 spin_once 로 '멈춘 뒤에 찍힌' 영상이 올 때까지 기다린다.
cv_bridge 를 쓰지 않고 numpy 로 바로 읽는다 (cv_bridge 와 numpy 버전이 안 맞는 문제를 피함).
"""
from __future__ import annotations

import time

import numpy as np

from .vision_refine import CameraIntrinsics, VisionError

_DTYPES = {'16UC1': np.uint16, 'mono16': np.uint16, '32FC1': np.float32}


def color_to_bgr(msg) -> np.ndarray:
    """sensor_msgs/Image (컬러 rgb8 · bgr8) → H × W × 3 BGR (OpenCV · YOLO 순서)."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise VisionError('VISION_FAILED', f'컬러 영상 형식 {msg.encoding!r} 은 지원하지 않음')
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    img = raw[:, :msg.width * 3].reshape(msg.height, msg.width, 3).copy()
    return img[:, :, ::-1].copy() if msg.encoding == 'rgb8' else img


def image_to_array(msg) -> np.ndarray:
    """sensor_msgs/Image (깊이) → H × W numpy 배열."""
    dtype = _DTYPES.get(msg.encoding)
    if dtype is None:
        raise VisionError('VISION_FAILED', f'깊이 영상 형식 {msg.encoding!r} 은 지원하지 않음')
    wire = np.dtype(dtype).newbyteorder('>' if msg.is_bigendian else '<')
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    row_bytes = msg.width * wire.itemsize
    return raw[:, :row_bytes].copy().view(wire).astype(dtype).reshape(msg.height, msg.width)


class WristCamera:
    """깊이 영상 · 카메라 내부값을 받아 두었다가 capture() 로 1장 꺼낸다."""

    def __init__(self, node, depth_topic: str, info_topic: str, color_topic: str = ''):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        self._node = node
        self._depth_msg = None
        self._depth_time = 0.0        # 이 프로세스가 영상을 받은 시각 (time.monotonic)
        self._intrinsics = None
        node.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        self._color_msg = None
        self._color_time = 0.0
        if color_topic:
            node.create_subscription(Image, color_topic, self._on_color, qos_profile_sensor_data)
        self._topics = (depth_topic, info_topic, color_topic)

    def _on_color(self, msg) -> None:
        self._color_msg = msg
        self._color_time = time.monotonic()

    def _on_depth(self, msg) -> None:
        self._depth_msg = msg
        self._depth_time = time.monotonic()

    def _on_info(self, msg) -> None:
        self._intrinsics = CameraIntrinsics.from_k(msg.k)

    def capture(self, timeout_s: float, settle_s: float) -> tuple[np.ndarray, CameraIntrinsics]:
        """settle_s 동안 기다린 뒤 그 뒤에 받은 깊이 영상 1장 + 내부값. 시간 안에 없으면 VisionError."""
        import rclpy

        asked = time.monotonic() + settle_s
        deadline = asked + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.05)
            fresh = self._depth_msg is not None and self._depth_time >= asked
            if fresh and self._intrinsics is not None:
                return image_to_array(self._depth_msg), self._intrinsics
        missing = '깊이 영상' if self._intrinsics is not None else 'camera_info'
        raise VisionError('VISION_FAILED', f'{timeout_s:.0f} 초 동안 {missing} 를 못 받음 '
                                           f'(토픽 {self._topics}, RealSense 노드가 켜져 있는지 확인)')

    def capture_rgbd(self, timeout_s: float, settle_s: float):
        """settle_s 뒤에 받은 컬러(BGR) · 깊이 · 내부값 1 벌. 컬러 토픽을 주고 만든 경우만."""
        import rclpy

        asked = time.monotonic() + settle_s
        deadline = asked + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.05)
            depth_new = self._depth_msg is not None and self._depth_time >= asked
            color_new = self._color_msg is not None and self._color_time >= asked
            fresh = depth_new and color_new
            if fresh and self._intrinsics is not None:
                return (color_to_bgr(self._color_msg), image_to_array(self._depth_msg),
                        self._intrinsics)
        raise VisionError('VISION_FAILED', f'{timeout_s:.0f} 초 동안 컬러 · 깊이 · camera_info 를 '
                                           f'다 못 받음 (토픽 {self._topics})')
