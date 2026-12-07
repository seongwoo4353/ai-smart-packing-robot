"""가짜 인지 노드 (통합 테스트용). 실제 perception 노드가 생기면 이 노드 대신 띄운다.

- Service /perception/objects  packing_interfaces/srv/PerceptionObjects : config/mock_seed.json "table" 을 그대로 돌려줌
  (class_name = 물성 딕셔너리 키. 결정 2026-11-27: 카메라는 객체 인식만, 물성은 DB)
- Service /perception/check    packing_interfaces/srv/PerceptionCheck   : 항상 통과 (param check_pass 로 바꿀 수 있음)
- Topic   /perception/inventory std_msgs/String (latched)               : 선반 위 수량 {"빼빼로": 2, ...} → 음성 수량 확인
  (UI 의 테스트 입력도 같은 토픽을 쓴다. 나중에 보낸 쪽 값이 남는다. 끄려면 publish_inventory:=false)

- Topic   /perception/scene     std_msgs/String (latched)               : 가짜 포인트클라우드 + 물건 상자 (UI 3D 화면, scene_sim.py)
  시작할 때 한 번, /perception/objects 요청마다 한 번 (2026-11-29 통합). 끄려면 publish_scene:=false

파라미터: seed (경로, 기본 config/mock_seed.json), frame_id (기본 shelf), publish_inventory (기본 true), check_pass (기본 true),
          publish_scene (기본 true)
"""
import json

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from packing_interfaces.msg import SceneObject
from packing_interfaces.srv import PerceptionCheck, PerceptionObjects
from integration_mock.scene_sim import encode_scene, scene_objects_from_seed, synthetic_scene
from integration_mock.seed import default_seed_path, inventory, load_seed, table_objects

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MockPerception(Node):
    def __init__(self):
        super().__init__("mock_perception")
        self.declare_parameter("seed", default_seed_path())
        self.declare_parameter("frame_id", "shelf")
        self.declare_parameter("publish_inventory", True)
        self.declare_parameter("check_pass", True)
        self.declare_parameter("publish_scene", True)
        self.seed = load_seed(self.get_parameter("seed").value)
        self.frame = self.get_parameter("frame_id").value
        self.count = 0

        self.create_service(PerceptionObjects, "/perception/objects", self.on_objects)
        self.create_service(PerceptionCheck, "/perception/check", self.on_check)
        if self.get_parameter("publish_inventory").value:
            self.inv_pub = self.create_publisher(String, "/perception/inventory", LATCHED)
            inv = inventory(self.seed)
            self.inv_pub.publish(String(data=json.dumps(inv, ensure_ascii=False)))
            self.get_logger().info(f"/perception/inventory 발행: {inv}")
        self.scene_pub = self.create_publisher(String, "/perception/scene", LATCHED)
        self.publish_scene("")
        self.get_logger().info(f"[MOCK] 인지 준비 (물건 {len(self.seed['table'])}개, frame={self.frame})")

    def on_objects(self, req, res):
        self.count += 1
        prid = f"MOCK-PR-{self.count:03d}"
        res.header.stamp = self.get_clock().now().to_msg()
        res.header.frame_id = self.frame
        for o in table_objects(self.seed):
            m = SceneObject()
            m.instance_id, m.perception_result_id = o["instance_id"], prid
            m.product_id, m.class_name, m.confidence = o["product_id"], o["class_name"], o["confidence"]
            m.frame_id = self.frame
            m.pose.position.x, m.pose.position.y, m.pose.position.z = o["position"]
            (m.pose.orientation.x, m.pose.orientation.y,
             m.pose.orientation.z, m.pose.orientation.w) = o["quat"]
            m.dimensions_m = Vector3(x=o["dims_m"][0], y=o["dims_m"][1], z=o["dims_m"][2])
            res.objects.append(m)
        res.success, res.message = True, f"[MOCK] {len(res.objects)}개"
        self.publish_scene(req.order_id)
        self.get_logger().info(f"/perception/objects order_id={req.order_id} → {len(res.objects)}개 ({prid})")
        return res

    def publish_scene(self, order_id):
        if not self.get_parameter("publish_scene").value:
            return
        objs = scene_objects_from_seed(table_objects(self.seed))
        pts, rgb = synthetic_scene(objs)
        self.scene_pub.publish(String(data=encode_scene(pts, rgb, objs, seq=self.count + 1, table_z_mm=0.0,
                                                        source="mock", order_id=order_id)))

    def on_check(self, req, res):
        res.success = True
        res.passed = bool(self.get_parameter("check_pass").value)
        res.message = f"[MOCK] {req.check_type} {'통과' if res.passed else '실패'}"
        self.get_logger().info(f"/perception/check {req.check_type} {req.instance_id or '(전체)'} → {res.message}")
        return res


def main():
    rclpy.init()
    node = MockPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
