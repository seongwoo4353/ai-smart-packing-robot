"""
==================================================================================================
[통합 메모 · AI / 통합 담당은 먼저 읽을 것] (2026-11-28, DB·온톨로지)
- DB 쪽은 카메라 · YOLO 를 돌리지 않는다. 인지(카메라 · YOLO)를 맡은 쪽이 서비스 클라이언트를 만들어
  **객체 인식된 물건의 좌표값을 /db/save_instances 요청에 담아 넘겨준다** → db_server 가 확인해 저장
- 클라이언트(인지 쪽)가 지켜야 할 것
    · 좌표 = 로봇 베이스 기준 (mm 권장. m 로 보내면 db_server 가 mm 로 바꿈), frame_id 도 채움
    · 픽셀(xywh)이 아니라 변환이 끝난 3D 좌표를 보냄 (깊이 · 카메라 내부값 · 찍은 순간 로봇 자세는 인지 쪽에 있음)
    · 다 보인(화면 가장자리에 안 걸린) 물건만 보냄. 잘린 물건의 중심 · 크기 · 방향은 틀림
    · 로봇이 멈춘 상태에서 찍은 사진의 좌표만 보냄
    · class_name = DB Product.product_name (예: pepero_almond, OREO_original, jelly_red). YOLO v6 의 peppero_almond 는 별칭으로 받음
    · 사진은 서비스로 보내지 않고 파일로 저장해 경로만 (PerceptionResult.original_image_path)
==================================================================================================

db_server: 실제 MongoDB · 온톨로지를 쓰는 DB 노드 (integration_mock 의 mock_db 대신 띄운다).

지금 구현한 것
- Service /ontology/dict  packing_interfaces/srv/OntologyDict : 물성 딕셔너리 JSON
    요청 keys[] (비면 전체) → success, message, dict_json
    {"키(인식 결과 이름)": {"size": [가로, 세로, 깊이] mm, "temperature": cool|warm|hot, "name": ...}}

- Service /db/save_instances  packing_interfaces/srv/SaveInstances : 인지 · 계획이 보낸 물건 좌표 → ProductInstance 저장
    요청 order_id, instances_json (ProductInstance 배열) → success, message
    좌표가 m 면 mm 로 바꾸고, product_id 가 비면 class_name 으로 채움 (db_server/instances.py)

- Topic   /db/order        std_msgs/String (구독) : 음성 노드 Order JSON → order_id 로 upsert
- Service /db/save_run     packing_interfaces/srv/SaveRun : 적재 완료 · 실패 → PackingResult upsert + Order 갱신
- Service /db/box          packing_interfaces/srv/DbBox   : 상자 목록 (size "" = 전체, 작은 것부터)
  (db_server/records.py, 형식은 integration_mock/mock_db.py 와 같음. box_id 는 DB 값 B001 · B002 · B003)
→ mock_db 가 하던 일을 모두 실제 MongoDB 로 한다. mock_db 와 동시에 띄우지 않는다

파라미터
- ontology_path : packing.ttl 경로 (기본: 현재 폴더에서 위로 data/ontology/packing.ttl 찾기)
- env_file      : MONGO_URI 가 든 .env (기본: 위로 db/.env 찾기). 환경변수 MONGO_URI 가 있으면 그게 먼저

실행
  ros2 run db_server db_server --ros-args -p ontology_path:=<경로> -p env_file:=<경로>
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from packing_interfaces.msg import BoxSpec
from packing_interfaces.srv import DbBox, OntologyDict, SaveInstances, SaveRun
from db_server.instances import save_instances
from db_server.records import list_boxes, save_order, save_run
from db_server.ontology_dict import DB_NAME, find_upward, make_response, mongo_uri


class DbServer(Node):
    def __init__(self):
        super().__init__("db_server")
        self.declare_parameter("ontology_path", find_upward("data/ontology/packing.ttl"))
        self.declare_parameter("env_file", find_upward("db/.env"))
        self.ttl = self.get_parameter("ontology_path").value
        self.uri = mongo_uri(self.get_parameter("env_file").value)

        if not self.ttl:
            self.get_logger().error("packing.ttl 을 찾지 못함 → -p ontology_path:=<경로>")
        if not self.uri:
            self.get_logger().error("MONGO_URI 없음 → -p env_file:=<db/.env 경로> 또는 환경변수 MONGO_URI")

        self.create_service(OntologyDict, "/ontology/dict", self.on_ontology_dict)
        self.create_service(SaveInstances, "/db/save_instances", self.on_save_instances)
        self.create_service(SaveRun, "/db/save_run", self.on_save_run)
        self.create_service(DbBox, "/db/box", self.on_box)
        self.create_subscription(String, "/db/order", self.on_order, 10)
        self._db = None
        self.get_logger().info(f"db_server 준비 (온톨로지 {self.ttl or '없음'}, MongoDB {'설정됨' if self.uri else '없음'})")

    def _log(self, ok, text):
        """rclpy 는 한 호출 자리에서 로그 수준을 바꾸면 ValueError (콜백이 죽어 서비스 응답이 안 감) → 수준별로 다른 줄."""
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)

    def db(self):
        """MongoDB 연결 (처음 쓸 때 한 번). 실패하면 None."""
        if self._db is None and self.uri:
            try:
                from pymongo import MongoClient
                client = MongoClient(self.uri, serverSelectionTimeoutMS=5000)
                client.admin.command("ping")
                self._db = client[DB_NAME]
            except Exception as e:
                self.get_logger().error(f"MongoDB 연결 실패: {type(e).__name__}")
        return self._db

    def on_save_instances(self, req, res):
        db = self.db()
        if db is None:
            res.success, res.message = False, "DB_ERROR: MongoDB 연결 안 됨"
        else:
            res.success, res.message = save_instances(db, req.instances_json, req.order_id)
        self._log(res.success, f"/db/save_instances {req.order_id or '-'} → {res.message}")
        return res

    def on_order(self, msg):
        db = self.db()
        if db is None:
            self.get_logger().error("/db/order 받음, 그런데 MongoDB 연결 안 됨 → 저장 못 함")
            return
        ok, m = save_order(db, msg.data)
        self._log(ok, f"/db/order → {m}")

    def on_save_run(self, req, res):
        db = self.db()
        if db is None:
            res.success, res.message = False, "DB_ERROR: MongoDB 연결 안 됨"
        else:
            res.success, res.message = save_run(db, req.order_id, req.packing_result_json, req.order_json)
        self._log(res.success and "경고" not in res.message, f"/db/save_run {req.order_id or '-'} → {res.message}")
        return res

    def on_box(self, req, res):
        db = self.db()
        if db is None:
            res.success, res.message = False, "DB_ERROR: MongoDB 연결 안 됨"
            return res
        boxes, res.message = list_boxes(db, req.size)
        for b in boxes:
            m = BoxSpec()
            m.box_id, m.box_name, m.size, m.label = b["box_id"], b["box_name"], b["size"], b["label"]
            m.length, m.width, m.height = b["length"], b["width"], b["height"]
            m.outer_mm.x, m.outer_mm.y, m.outer_mm.z = (float(v) for v in b["outer_mm"])
            res.boxes.append(m)
        res.success = bool(res.boxes)
        self.get_logger().info(f"/db/box size={req.size!r} → {res.message}")
        return res

    def on_ontology_dict(self, req, res):
        res.success, res.message, res.dict_json = make_response(self.uri, self.ttl, list(req.keys))
        self._log(res.success, f"/ontology/dict {list(req.keys) or '전체'} → {res.message}")
        return res


def main():
    rclpy.init()
    node = DbServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
