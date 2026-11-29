"""/ontology/dict 응답 만들기 (ROS 없이 동작하는 부분).

크기 = MongoDB Product (length · width · height, mm, 안쪽 기준 아님 · 상품 실측)
온도 = 온톨로지 packing.ttl 의 클래스 (ColdProduct → cool, WarmProduct → warm, HotProduct → hot)
두 곳은 product_id (P001 ...) 로 연결한다. 딕셔너리 키는 product_name (= 인식 결과 이름).

응답 JSON (packing_interfaces/srv/OntologyDict, 결정 2026-11-27 공통)
  {"pepero_almond": {"size": [164, 88, 25], "temperature": "cool", "name": "pepero_almond"}, ...}
키 별칭 (2026-11-29 통합): 정본은 pepero_almond. YOLO v6 가 내는 peppero_almond 로 요청해도 같은 상품을 그 키로 돌려준다

CLI (ROS 없이 결과 확인, MongoDB 읽기만 함)
  python3 -m db_server.ontology_dict --ttl data/ontology/packing.ttl --env db/.env [키 ...]
"""
import json
import os

SP = "http://example.org/smart-packing#"
TEMP_CLASS = {"ColdProduct": "cool", "WarmProduct": "warm", "HotProduct": "hot"}
DEFAULT_TEMP = "warm"          # 온톨로지에 온도가 없을 때 (계획도 온도가 없으면 warm 으로 본다)
DB_NAME = "AI_Smart_Packing_Robot"
# 인식 결과 이름 별칭 → DB Product.product_name (정본). 모델을 다시 학습해 이름이 같아지면 지운다
KEY_ALIAS = {"peppero_almond": "pepero_almond"}


def load_temperatures(ttl_path):
    """packing.ttl → {product_id: "cool" | "warm" | "hot"}."""
    from rdflib import Graph, Literal, Namespace, RDF
    ns = Namespace(SP)
    g = Graph()
    g.parse(ttl_path)
    out = {}
    for ind, pid in g.subject_objects(ns.productId):
        if not isinstance(pid, Literal):
            continue
        for cls, temp in TEMP_CLASS.items():
            if (ind, RDF.type, ns[cls]) in g:
                out[str(pid)] = temp
                break
    return out


def fetch_products(uri, db_name=DB_NAME, timeout_ms=5000):
    """MongoDB Product 전체 (읽기만). 실패하면 예외."""
    from pymongo import MongoClient
    client = MongoClient(uri, serverSelectionTimeoutMS=timeout_ms)
    try:
        return list(client[db_name].Product.find({}, {"_id": 0}))
    finally:
        client.close()


def build_dict(products, temps, keys=()):
    """products: Product 문서 목록, temps: {product_id: 온도}, keys: 요청 키 (비면 전체).

    → (dict, missing, no_temp)
      missing = DB 에 없는 키, no_temp = 온톨로지에 온도가 없어 DEFAULT_TEMP 로 채운 키
    """
    by_name = {p["product_name"]: p for p in products if p.get("product_name")}
    want = list(dict.fromkeys(keys)) or list(by_name)
    out, missing, no_temp = {}, [], []
    for k in want:
        p = by_name.get(k) or by_name.get(KEY_ALIAS.get(k, ""))
        if p is None:
            missing.append(k)
            continue
        size = [p.get("length"), p.get("width"), p.get("height")]
        if not all(isinstance(v, (int, float)) for v in size):
            missing.append(k)               # 크기가 비어 있으면 계획이 쓸 수 없음 → 없는 것으로
            continue
        temp = temps.get(p.get("product_id"))
        if temp is None:
            no_temp.append(k)
            temp = DEFAULT_TEMP
        out[k] = {"size": size, "temperature": temp, "name": p.get("name_ko") or k}
    return out, missing, no_temp


def make_response(uri, ttl_path, keys=()):
    """→ (success, message, dict_json). 예외를 밖으로 던지지 않는다."""
    try:
        temps = load_temperatures(ttl_path)
    except Exception as e:
        return False, f"ONTOLOGY_ERROR: {type(e).__name__}: {e}", "{}"
    try:
        products = fetch_products(uri)
    except Exception as e:                  # 접속 주소가 메시지에 섞이지 않게 종류만
        return False, f"DB_ERROR: {type(e).__name__}", "{}"
    d, missing, no_temp = build_dict(products, temps, keys)
    msg = f"{len(d)}개"
    if missing:
        msg += f", 없는 키: {missing}"
    if no_temp:
        msg += f", 온도 없음({DEFAULT_TEMP}로 채움): {no_temp}"
    return bool(d), msg, json.dumps(d, ensure_ascii=False)


def find_upward(rel_path, start=None):
    """start(기본 현재 폴더)에서 위로 올라가며 rel_path 를 찾는다. 없으면 ""."""
    d = os.path.abspath(start or os.getcwd())
    while True:
        p = os.path.join(d, rel_path)
        if os.path.exists(p):
            return p
        parent = os.path.dirname(d)
        if parent == d:
            return ""
        d = parent


def mongo_uri(env_file=""):
    """MONGO_URI 환경변수 → 없으면 env_file(.env) 에서 읽는다."""
    if os.environ.get("MONGO_URI"):
        return os.environ["MONGO_URI"]
    if env_file and os.path.exists(env_file):
        from dotenv import dotenv_values
        return dotenv_values(env_file).get("MONGO_URI", "") or ""
    return ""


def main():
    import argparse
    ap = argparse.ArgumentParser(description="/ontology/dict 응답을 ROS 없이 출력")
    ap.add_argument("keys", nargs="*", help="인식 결과 이름 (비면 전체)")
    ap.add_argument("--ttl", default=find_upward("data/ontology/packing.ttl"))
    ap.add_argument("--env", default=find_upward("db/.env"))
    a = ap.parse_args()
    ok, msg, dj = make_response(mongo_uri(a.env), a.ttl, a.keys)
    print(f"success = {ok}\nmessage = {msg}\ndict_json =")
    print(json.dumps(json.loads(dj), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
