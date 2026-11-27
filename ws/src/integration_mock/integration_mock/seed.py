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
    """size 가 "" 이면 전체. small | medium | large 또는 box_id("1"/"2"/"2-1") 둘 다 받는다."""
    if not size:
        return list(seed["boxes"])
    return [b for b in seed["boxes"] if size in (b["size"], b["box_id"])]


def inventory(seed):
    """선반 위 수량 {"빼빼로": 2, ...} → /perception/inventory (음성 노드 수량 확인용)."""
    names = {p["product_id"]: p["product_name"] for p in seed["products"]}
    out = {}
    for t in seed["table"]:
        name = names.get(t["product_id"], t["product_id"])
        out[name] = out.get(name, 0) + 1
    return out


def table_objects(seed):
    """가짜 인식 결과 목록 (dict). 위치 m, 크기 m (물체 좌표계 x = 긴 변, y = 짧은 변, z = 높이), 쿼터니언."""
    prods = products_by_id(seed)
    out = []
    for k, t in enumerate(seed["table"], 1):
        p = prods[t["product_id"]]
        yaw = math.radians(t.get("yaw_deg", 0.0))
        out.append({
            "instance_id": f"MOCK-INS-{k:03d}",
            "product_id": t["product_id"],
            "class_name": t.get("class_name", t["product_id"]),
            "confidence": 0.95,
            # z = 물건 바닥면 높이 (작업면 기준). [미정] 위치가 바닥면 중심인지 한가운데인지 → 제어 · 인지 협의
            "position": (t["x"], t["y"], 0.0),
            "quat": (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)),
            "dims_m": (p["length"] / 1000.0, p["width"] / 1000.0, p["height"] / 1000.0),
        })
    return out
