"""가짜 데이터 읽기 (ROS 없이 테스트 가능). config/mock_seed.json"""
import json
import math
import os


def default_seed_path():
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "mock_seed.json")
    if os.path.isfile(here):                       # 소스 트리에서 실행
        return here
    try:                                           # colcon 설치 후
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("integration_mock"), "config", "mock_seed.json")
    except Exception:
        return here


def load_seed(path=None):
    with open(path or default_seed_path(), encoding="utf-8") as f:
        return json.load(f)


def products_by_id(seed):
    return {p["product_id"]: p for p in seed["products"]}


def find_boxes(seed, size=""):
    """size 가 "" 이면 전체. small | medium | large, box_id(B001 · B002 · B003), 호수 post_no("1"/"2"/"2-1") 모두 받는다."""
    if not size:
        return list(seed["boxes"])
    return [b for b in seed["boxes"] if size in (b["size"], b["box_id"], b.get("post_no"))]


def products_by_key(seed):
    """물성 딕셔너리 키(인식 결과 영어 이름) → 상품."""
    return {p["key"]: p for p in seed["products"]}


def ontology_dict(seed, keys=()):
    """/ontology/dict 응답 딕셔너리 (결정 2026-11-27). keys 가 비면 전체. → (dict, 없는 키 목록)"""
    by_key = products_by_key(seed)
    want = list(keys) or list(by_key)
    out = {k: {"size": list(by_key[k]["size"]), "temperature": by_key[k]["temperature"], "name": by_key[k]["product_name"]}
           for k in want if k in by_key}
    return out, [k for k in want if k not in by_key]


def inventory(seed):
    """선반 위 수량 {"빼빼로": 2, ...} → /perception/inventory (음성 노드 수량 확인용)."""
    names = {p["product_id"]: p["product_name"] for p in seed["products"]}
    out = {}
    for t in seed["table"]:
        name = names.get(t["product_id"], t["product_id"])
        out[name] = out.get(name, 0) + 1
    return out


def table_objects(seed):
    """가짜 인식 결과 목록 (dict). 위치 m, 쿼터니언. class_name = 물성 딕셔너리 키.
    dims_m 는 계획의 오검출 비교용 값일 뿐이다 (결정 2026-11-27: 카메라는 물성을 재지 않음, 크기는 DB 딕셔너리)."""
    prods = products_by_id(seed)
    out = []
    for k, t in enumerate(seed["table"], 1):
        p = prods[t["product_id"]]
        yaw = math.radians(t.get("yaw_deg", 0.0))
        out.append({
            "instance_id": f"MOCK-INS-{k:03d}",
            "product_id": t["product_id"],
            "class_name": t["class_name"],
            "confidence": 0.95,
            # z = 물건 바닥면 높이 (작업면 기준). [미정] 위치가 바닥면 중심인지 한가운데인지 → 제어 · 인지 협의
            "position": (t["x"], t["y"], 0.0),
            "quat": (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)),
            "dims_m": tuple(v / 1000.0 for v in p["size"]),
        })
    return out
