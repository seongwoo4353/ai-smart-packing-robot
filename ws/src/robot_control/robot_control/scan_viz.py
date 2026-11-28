"""카메라 스캔 결과를 RViz 로 보기 (ROS).

  /robot_control/scan_cloud    sensor_msgs/PointCloud2  물건마다 색이 다른 3D 점 (포인트클라우드) + 주변 회색 점
  /robot_control/scan_markers  visualization_msgs/MarkerArray
       - 물건마다 상자: 잰 중심 · 방향 · 윤곽 크기 · 잰 높이 (통과 초록 · 제외 빨강, 반투명)
       - 이름표: 클래스 · 크기 · 통과 여부
       - 설정 작업대 높이 (얇은 회색 판) → 점들이 판 위에 앉아 있으면 높이가 맞음

RViz: Fixed Frame = base_link, Add → By topic 에서 위 두 토픽 (README "카메라로 집기" 의 rviz 설정 파일 사용 가능)
두 토픽 모두 '마지막 값 유지(transient local)' 라 RViz 를 나중에 켜도 보인다 (노드가 살아 있는 동안).
"""
from __future__ import annotations

import math

import numpy as np

from .camera_scan import ScanResult, _ascii

CLOUD_TOPIC = '/robot_control/scan_cloud'
MARKER_TOPIC = '/robot_control/scan_markers'
PALETTE = [(255, 80, 80), (80, 160, 255), (255, 200, 40), (180, 90, 255), (40, 220, 200)]
MAX_POINTS_PER_OBJECT = 20000


def _rgb_float(r: int, g: int, b: int) -> float:
    """PCL 방식 rgb (uint32 를 float32 로 담음)."""
    return np.array([(r << 16) | (g << 8) | b], dtype=np.uint32).view(np.float32)[0]


class ScanViz:
    def __init__(self, node, frame_id: str = 'base_link'):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2
        from visualization_msgs.msg import MarkerArray

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._node, self._frame = node, frame_id
        self._cloud_pub = node.create_publisher(PointCloud2, CLOUD_TOPIC, qos)
        self._marker_pub = node.create_publisher(MarkerArray, MARKER_TOPIC, qos)

    def publish(self, result: ScanResult, table_z_mm: float) -> None:
        self._cloud_pub.publish(self._cloud(result))
        self._marker_pub.publish(self._markers(result, table_z_mm))

    # ------------------------------------------------ 포인트클라우드
    def _cloud(self, result: ScanResult):
        from sensor_msgs.msg import PointField
        from sensor_msgs_py import point_cloud2

        chunks = []
        if result.scene_points is not None and len(result.scene_points):
            chunks.append((result.scene_points, (150, 150, 150)))
        for k, obj in enumerate(result.objects):
            m = obj.measurement
            if m is None or m.points_xyz is None or not len(m.points_xyz):
                continue
            pts = m.points_xyz
            if len(pts) > MAX_POINTS_PER_OBJECT:
                pts = pts[np.linspace(0, len(pts) - 1, MAX_POINTS_PER_OBJECT).astype(int)]
            chunks.append((pts, PALETTE[k % len(PALETTE)]))
        dtype = [('x', np.float32), ('y', np.float32), ('z', np.float32), ('rgb', np.float32)]
        total = sum(len(p) for p, _ in chunks)
        data = np.zeros(total, dtype=dtype)
        i = 0
        for pts, color in chunks:
            n = len(pts)
            data['x'][i:i + n] = pts[:, 0] / 1000.0
            data['y'][i:i + n] = pts[:, 1] / 1000.0
            data['z'][i:i + n] = pts[:, 2] / 1000.0
            data['rgb'][i:i + n] = _rgb_float(*color)
            i += n
        fields = [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                  for k, n in enumerate(('x', 'y', 'z', 'rgb'))]
        return point_cloud2.create_cloud(self._header(), fields, data)

    # ------------------------------------------------ 상자 · 이름표
    def _markers(self, result: ScanResult, table_z_mm: float):
        from visualization_msgs.msg import Marker, MarkerArray

        out = MarkerArray()
        clear = Marker()
        clear.header, clear.action = self._header(), Marker.DELETEALL
        out.markers.append(clear)
        table = self._marker(0, 'table', Marker.CUBE, (0.55, -0.15, table_z_mm / 1000.0 - 0.001),
                             0.0, (0.5, 0.5, 0.002), (0.6, 0.6, 0.6, 0.25))
        out.markers.append(table)
        for k, obj in enumerate(result.objects):
            m = obj.measurement
            if m is None:
                continue
            h = max(m.top_z_mm - table_z_mm, 2.0)
            rgba = (0.1, 0.8, 0.2, 0.35) if obj.accepted else (0.9, 0.1, 0.1, 0.35)
            out.markers.append(self._marker(
                k + 1, 'objects', Marker.CUBE,
                (m.center_mm[0] / 1000.0, m.center_mm[1] / 1000.0, (table_z_mm + h / 2) / 1000.0),
                m.yaw_deg, (m.size_mm[0] / 1000.0, m.size_mm[1] / 1000.0, h / 1000.0), rgba))
            text = self._marker(k + 101, 'labels', Marker.TEXT_VIEW_FACING,
                                (m.center_mm[0] / 1000.0, m.center_mm[1] / 1000.0,
                                 (m.top_z_mm + 40.0) / 1000.0), 0.0, (0.0, 0.0, 0.025),
                                (1.0, 1.0, 1.0, 1.0))
            status = 'OK' if obj.accepted else f'X {obj.reason}'
            size = f'{m.size_mm[0]:.0f}x{m.size_mm[1]:.0f}'
            text.text = _ascii(f'{obj.label} {size} h{h:.0f} {status}')
            out.markers.append(text)
        return out

    def _marker(self, mid, ns, kind, xyz, yaw_deg, scale, rgba):
        from visualization_msgs.msg import Marker

        mk = Marker()
        mk.header, mk.ns, mk.id, mk.type, mk.action = self._header(), ns, mid, kind, Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = (float(v) for v in xyz)
        half = math.radians(yaw_deg) / 2.0
        mk.pose.orientation.z, mk.pose.orientation.w = math.sin(half), math.cos(half)
        mk.scale.x, mk.scale.y, mk.scale.z = (float(v) for v in scale)
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = (float(v) for v in rgba)
        return mk

    def _header(self):
        from std_msgs.msg import Header
        h = Header()
        h.frame_id = self._frame
        h.stamp = self._node.get_clock().now().to_msg()
        return h
