"""가짜 DB 노드 (통합 테스트용). 실제 db_server(MongoDB)가 생기면 이 노드 대신 띄운다.

MongoDB 대신 컬렉션별 JSON 파일에 저장한다: <out_dir>/Order.json, PackingResult.json, ProductInstance.json

- Topic   /db/order          std_msgs/String (구독)                 : 음성 노드의 Order 기록 → Order upsert (order_id)
- Service /ontology/query    packing_interfaces/srv/OntologyQuery    : 물품 속성 (크기 · 무게 · 온도 · 형태 ...)
- Service /db/box            packing_interfaces/srv/DbBox            : 상자 1 · 2 · 2-1호 (size "" 이면 전체)
- Service /db/save_instances packing_interfaces/srv/SaveInstances    : ProductInstance upsert (instance_id)
- Service /db/save_run       packing_interfaces/srv/SaveRun          : PackingResult upsert + Order 갱신(items[].product_id)

Order 는 두 번 들어온다: ① 음성 /db/order (box · box_id · box_source 포함) ② 계획 save_run (product_id 채움).
②가 ①보다 먼저 오거나 ①이 빠져도 order_id 로 upsert 하므로 기록이 남는다 (인터페이스 6번 문제 대응).

파라미터: seed (기본 config/mock_seed.json), out_dir (기본 ~/.ros/integration_mock_db)
"""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from packing_interfaces.msg import BoxSpec, ProductInfo
from packing_interfaces.srv import DbBox, OntologyQuery, SaveInstances, SaveRun
from integration_mock.seed import default_seed_path, find_boxes, load_seed, products_by_id
from integration_mock.store import JsonStore


class MockDb(Node):
    def __init__(self):
        super().__init__("mock_db")
        self.declare_parameter("seed", default_seed_path())
        self.declare_parameter("out_dir", "~/.ros/integration_mock_db")
        self.seed = load_seed(self.get_parameter("seed").value)
        self.products = products_by_id(self.seed)
        self.box_ids = {b["box_id"] for b in self.seed["boxes"]}
        self.store = JsonStore(self.get_parameter("out_dir").value)

        self.create_subscription(String, "/db/order", self.on_order, 10)
        self.create_service(OntologyQuery, "/ontology/query", self.on_ontology)
        self.create_service(DbBox, "/db/box", self.on_box)
        self.create_service(SaveInstances, "/db/save_instances", self.on_save_instances)
        self.create_service(SaveRun, "/db/save_run", self.on_save_run)
        self.get_logger().info(f"[MOCK] DB 준비 (저장 위치 {self.store.out_dir}, 상자 {sorted(self.box_ids)})")

    # ---------- /db/order ----------
    def on_order(self, msg):
        try:
            doc = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error(f"/db/order JSON 아님: {msg.data}")
            return
        if not doc.get("order_id"):
            self.get_logger().error(f"/db/order 에 order_id 없음: {doc}")
            return
        if doc.get("box_id") and doc["box_id"] not in self.box_ids:
            self.get_logger().warn(f"Order.box_id={doc['box_id']!r} 가 Box 에 없음")
        how = self.store.upsert("Order", "order_id", doc)
        self.get_logger().info(f"Order {how}: {doc['order_id']} box_id={doc.get('box_id')} "
                               f"({doc.get('box_source')}) items={doc.get('items')}")

    # ---------- /ontology/query ----------
    def on_ontology(self, req, res):
        ids = list(req.product_ids) or list(self.products)
        missing = [i for i in ids if i not in self.products]
        for pid in ids:
            p = self.products.get(pid)
            if p is None:
                continue
            m = ProductInfo()
            m.product_id, m.product_name = p["product_id"], p["product_name"]
            m.width, m.length, m.height = float(p["width"]), float(p["length"]), float(p["height"])
            m.weight_g, m.is_valuable, m.fragility = float(p["weight_g"]), bool(p["is_valuable"]), float(p["fragility"])
            m.temperature, m.shape, m.grip_width_mm = p["temperature"], p["shape"], float(p["grip_width_mm"])
            res.products.append(m)
        res.success = bool(res.products)
        res.message = f"[MOCK] {len(res.products)}개" + (f", 없는 상품: {missing}" if missing else "")
        self.get_logger().info(f"/ontology/query {ids} → {res.message}")
        return res

    # ---------- /db/box ----------
    def on_box(self, req, res):
        for b in find_boxes(self.seed, req.size):
            m = BoxSpec()
            m.box_id, m.box_name = b["box_id"], b["box_name"]
            m.width, m.length, m.height = float(b["width"]), float(b["length"]), float(b["height"])
            m.size, m.label = b["size"], b["label"]
            m.outer_mm.x, m.outer_mm.y, m.outer_mm.z = (float(v) for v in b["outer_mm"])
            res.boxes.append(m)
        res.success = bool(res.boxes)
        res.message = f"[MOCK] 상자 {[b.box_id for b in res.boxes]}"
        self.get_logger().info(f"/db/box size={req.size!r} → {res.message}")
        return res

    # ---------- /db/save_instances ----------
    def on_save_instances(self, req, res):
        try:
            docs = json.loads(req.instances_json or "[]")
            for d in docs:
                self.store.upsert("ProductInstance", "instance_id", d)
            res.success, res.message = True, f"[MOCK] ProductInstance {len(docs)}개"
        except (json.JSONDecodeError, AttributeError) as e:
            res.success, res.message = False, f"instances_json 오류: {e}"
        self.get_logger().info(f"/db/save_instances {req.order_id} → {res.message}")
        return res

    # ---------- /db/save_run ----------
    def on_save_run(self, req, res):
        try:
            pr = json.loads(req.packing_result_json or "{}")
            order = json.loads(req.order_json) if req.order_json else None
        except json.JSONDecodeError as e:
            res.success, res.message = False, f"JSON 오류: {e}"
            return res
        warns = []
        if pr.get("box_id") not in self.box_ids:
            warns.append(f"PackingResult.box_id={pr.get('box_id')!r} 가 Box 에 없음")
        known = {d.get("order_id") for d in self.store.all("Order")}
        if req.order_id not in known:
            warns.append("음성 /db/order 기록이 없어 계획 값으로 Order 를 새로 만듦")
        if pr:
            self.store.upsert("PackingResult", "packing_result_id", pr)
        if order:
            self.store.upsert("Order", "order_id", order)   # None 인 값(box 등)은 음성 기록 값을 유지
        res.success = True
        res.message = "[MOCK] 저장" + (f" (경고: {'; '.join(warns)})" if warns else "")
        log = self.get_logger().warn if warns else self.get_logger().info
        log(f"/db/save_run {req.order_id} {pr.get('packing_status')} box_id={pr.get('box_id')} → {res.message}")
        return res


def main():
    rclpy.init()
    node = MockDb()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
