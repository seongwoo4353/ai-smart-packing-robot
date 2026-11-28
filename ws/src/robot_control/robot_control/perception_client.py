"""인지 서비스 /perception/objects 부르기 (ROS). 바꾸기는 perception_adapter.py 가 한다.

  packing_interfaces/srv/PerceptionObjects
    요청: order_id
    응답: success, message, header(frame_id = 선반 좌표계), SceneObject[] objects

실제 인지 노드가 없으면 통합 파트의 가짜 인지 노드로 시험한다:
  ros2 run integration_mock mock_perception
"""
from __future__ import annotations

from .perception_adapter import SceneItems, items_from_scene


class PerceptionUnavailable(Exception):
    """인지 서비스가 없거나 응답이 실패."""


def request_scene(node, cfg: dict, order_id: str = '') -> SceneItems:
    """/perception/objects 를 한 번 불러 작업대 위 물건 목록을 ItemSpec 으로 돌려준다."""
    import rclpy
    from packing_interfaces.srv import PerceptionObjects

    p = cfg['perception']
    timeout_s = float(p['timeout_s'])
    client = node.create_client(PerceptionObjects, p['service'])
    try:
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise PerceptionUnavailable(f"{p['service']} 서비스가 {timeout_s:.0f} 초 안에 안 보임 "
                                        f'(인지 노드 또는 integration_mock mock_perception 실행 확인)')
        request = PerceptionObjects.Request()
        request.order_id = order_id or p.get('order_id') or 'pick_test'
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        response = future.result()
        if response is None:
            raise PerceptionUnavailable(f"{p['service']} 응답이 {timeout_s:.0f} 초 안에 안 옴")
        if not response.success:
            raise PerceptionUnavailable(f"{p['service']} 실패: {response.message}")
        return items_from_scene(response.objects, response.header.frame_id, cfg)
    finally:
        node.destroy_client(client)
