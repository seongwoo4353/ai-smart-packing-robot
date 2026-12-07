"""/db/save_instances: 인지 · 계획이 보낸 물건 인식 결과(좌표)를 확인해 MongoDB ProductInstance 에 저장 (ROS 없이 동작하는 부분).

받는 형식 (packing_interfaces/srv/SaveInstances.instances_json, ProductInstance 배열)
  [{"instance_id": "INS_...", "product_id": "P002" 또는 비움, "class_name": "OREO_original"(선택),
    "perception_result_id": "PR_...",
    "instance_pose": {"position": {"x", "y", "z"}, "orientation": {"x", "y", "z", "w"}, "frame_id": "base"},
    "yaw_deg" · "measured_size_mm" (선택, 있으면 그대로 저장)}]

확인 · 바꾸는 것
  - 좌표 단위: DB 규칙은 mm. 한 물건의 |x|, |y|, |z| 가 모두 M_LIMIT(3.0) 이하면 m 로 보고 ×1000
    (계획 노드는 m · frame_id "shelf" 로 보냄. 로봇 도달 범위가 1 m 안쪽이라 mm 값이 전부 3 이하일 수 없음)
  - product_id: 비었거나 DB 에 없으면 class_name(또는 product_id 자리에 온 이름)으로 Product.product_name 에서 찾음
    (KEY_ALIAS 별칭도 봄: YOLO 의 peppero_almond → DB 의 pepero_almond)
  - instance_id 가 없거나 position 이 숫자 3개가 아니면 그 물건은 저장 안 함 (errors)
  - 같은 instance_id 는 덮어씀 (upsert, mock_db 와 같음)
"""
import json

from db_server.ontology_dict import KEY_ALIAS   # 인식 이름 별칭 (peppero_almond → pepero_almond)

M_LIMIT = 3.0


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def prepare_instances(instances_json, products):
    """→ (저장할 문서 목록, 경고 목록, 오류 목록). products: Product 문서 목록."""
    try:
        docs = json.loads(instances_json or "[]")
    except json.JSONDecodeError as e:
        return [], [], [f"instances_json 이 JSON 이 아님: {e}"]
    if isinstance(docs, dict):
        docs = [docs]
    if not isinstance(docs, list):
        return [], [], ["instances_json 은 배열(또는 객체 1개)이어야 함"]

    by_id = {p.get("product_id"): p for p in products}
    by_name = {p.get("product_name"): p for p in products}
    out, warns, errs = [], [], []
    for i, d in enumerate(docs, 1):
        tag = f"#{i}"
        if not isinstance(d, dict):
            errs.append(f"{tag}: 객체가 아님")
            continue
        iid = d.get("instance_id")
        if not iid:
            errs.append(f"{tag}: instance_id 없음")
            continue
        tag = iid
        pose = d.get("instance_pose") if isinstance(d.get("instance_pose"), dict) else {}
        pos = pose.get("position") if isinstance(pose.get("position"), dict) else {}
        xyz = [pos.get(k) for k in ("x", "y", "z")]
        if not all(_num(v) for v in xyz):
            errs.append(f"{tag}: instance_pose.position 의 x · y · z 가 숫자가 아님 ({pos})")
            continue
        if max(abs(v) for v in xyz) <= M_LIMIT:
            xyz = [v * 1000.0 for v in xyz]
            warns.append(f"{tag}: 좌표를 m 로 보고 mm 로 바꿈")

        pid, name = d.get("product_id") or "", d.get("class_name") or ""
        if pid not in by_id:
            key = name or pid                                  # product_id 자리에 이름이 온 경우도
            p = by_name.get(key) or by_name.get(KEY_ALIAS.get(key, ""))
            if p is not None:
                if pid:
                    warns.append(f"{tag}: product_id {pid!r} → {p['product_id']} (이름으로 찾음)")
                pid, name = p["product_id"], p["product_name"]
            else:
                warns.append(f"{tag}: DB Product 에 없는 상품 (product_id={pid!r}, class_name={name!r}) → product_id 없이 저장")
                pid = None
        elif not name:
            name = by_id[pid].get("product_name", "")

        ori = pose.get("orientation") if isinstance(pose.get("orientation"), dict) else {}
        q = {k: float(ori.get(k, 1.0 if k == "w" else 0.0)) for k in ("x", "y", "z", "w")}
        doc = {"instance_id": iid, "product_id": pid, "class_name": name or None,
               "perception_result_id": d.get("perception_result_id"),
               "instance_pose": {"position": {k: round(v, 1) for k, v in zip(("x", "y", "z"), xyz)},
                                 "orientation": q, "frame_id": pose.get("frame_id") or ""}}
        for k in ("yaw_deg", "measured_size_mm"):              # 있으면 그대로 (vision_scan · 인지 쪽 추가 칸)
            if k in d:
                doc[k] = d[k]
        out.append(doc)
    return out, warns, errs


def save_instances(db, instances_json, order_id=""):
    """→ (success, message). db: pymongo Database. 예외를 밖으로 던지지 않는다."""
    try:
        products = list(db.Product.find({}, {"_id": 0}))
    except Exception as e:
        return False, f"DB_ERROR: {type(e).__name__}"
    docs, warns, errs = prepare_instances(instances_json, products)
    if not docs:
        return False, "저장할 물건 없음" + (f": {errs}" if errs else "")
    try:
        for d in docs:
            db.ProductInstance.replace_one({"instance_id": d["instance_id"]}, d, upsert=True)
    except Exception as e:
        return False, f"DB_ERROR: {type(e).__name__}"
    msg = f"ProductInstance {len(docs)}개 저장 (order {order_id or '-'})"
    if errs:
        msg += f", 저장 안 함: {errs}"
    if warns:
        msg += f", 참고: {warns}"
    return True, msg
