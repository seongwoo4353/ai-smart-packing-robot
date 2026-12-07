"""인지 파트 YOLO 결과 → 계획 입력 연결.

인지 파트 학습 결과 (2026-11-26, train_peppero_v1, Roboflow 'packing-products' v2)
  - 모델: YOLOv8n-seg (인스턴스 분할), imgsz 640, 100 epoch 설정 · patience 20, 98 epoch 기록
  - 클래스: 1개 'peppero_almond' (nc=1). 오레오·몽쉘·마이쮸는 아직 학습 안 됨
  - 검증: 이미지 7장. mAP50 1.0 이지만 검증 세트가 작아 일반화 성능을 말하기 어렵다
  - 혼동 행렬: 빼빼로 7개 모두 검출, 배경을 빼빼로로 잘못 검출 24건 (예: 사람 팔을 신뢰도 0.9 로 검출)
    → 신뢰도만으로는 오검출을 못 거른다. 계획 쪽에서 '측정 크기 vs DB 크기' 로 한 번 더 거른다 (아래)

이 파일이 하는 일
  1) YOLO 클래스 이름 → DB product_id  (map_class)
  2) 오검출 거르기: 측정 크기가 DB 크기와 크게 다르면 제외 (filter_false_positives)
"""
from __future__ import annotations

from dataclasses import replace

from .grasp import SceneObj
from .ontology import ProductInfo

# YOLO 클래스 이름 → MongoDB Product.product_id
# YOLO 가 학습한 이름이 DB product_name 과 다를 때만 적는다. 다이제 · 초코송이 · 초코비 · 초코픽 클래스 이름은 [미정: 인지]
CLASS_TO_PRODUCT_DEFAULT = {
    # YOLO 클래스 이름 → MongoDB Product.product_id (DB 기준, 2026-11-29). product_id 가 그대로 와도 받음
    "peppero_almond": "P001", "pepero_almond": "P001",     # 빼빼로 (best.pt names = {0: 'peppero_almond'})
    "OREO_original": "P002", "oreo": "P002",               # 오레오
    "jelly_red": "P003", "mychew": "P003", "mychew_grape": "P003",   # 마이쮸
    # 2026-11-29 DB 기준: 몽쉘(pie · monshell) 삭제 — P004 는 다이제. 새 상품은 클래스 이름 = DB product_name 이면 자동으로 찾음
}


def map_class(label: str, class_map: dict[str, str] | None = None) -> str:
    """YOLO 클래스 이름(또는 이미 product_id)을 product_id 로. 모르는 이름은 그대로 돌려준다."""
    m = class_map or CLASS_TO_PRODUCT_DEFAULT
    key = (label or "").strip()
    return m.get(key, m.get(key.lower(), key))


def _norm(name: str) -> str:
    """비교용: 소문자, 영문 · 숫자만 ("OREO_original" → "oreooriginal")."""
    return "".join(ch for ch in (name or "").lower() if ch.isalnum())


def resolve_class(label: str, products: dict[str, ProductInfo], class_map: dict[str, str] | None = None,
                  fuzzy_cutoff: float = 0.85) -> tuple[str, str, str]:
    """YOLO 클래스 이름 → MongoDB Product 에서 (product_id, product_name, 메모). 2026-11-27.

    찾는 순서
      1) 이미 product_id 면 그대로                 "P001"
      2) product_name 과 같음                     "jelly_red" → P003
      3) 대소문자 · 밑줄 무시하고 같음              "oreo_original" → P002
      4) 철자가 거의 같음 (difflib ≥ fuzzy_cutoff) "peppero_almond" → P001 (pepero_almond), 메모에 남김
      5) 고정 표(class_map, 예전 클래스 이름)      "mychew_grape" → P003
    못 찾으면 ("", "", 메모) — 주문 매칭에서 UNKNOWN_PRODUCT 로 처리된다.
    """
    import difflib
    key = (label or "").strip()
    if not key:
        return "", "", "클래스 이름 없음"
    if key in products:
        return key, products[key].product_name, ""
    by_name = {p.product_name: pid for pid, p in products.items()}
    if key in by_name:
        return by_name[key], key, ""
    by_norm = {_norm(n): pid for n, pid in by_name.items()}
    if _norm(key) in by_norm:
        pid = by_norm[_norm(key)]
        return pid, products[pid].product_name, ""
    close = difflib.get_close_matches(_norm(key), list(by_norm), n=1, cutoff=fuzzy_cutoff)
    if close:
        pid = by_norm[close[0]]
        name = products[pid].product_name
        return pid, name, f"클래스 '{key}' ≈ DB '{name}' ({pid}) 로 봄 (철자 다름)"
    pid = map_class(key, class_map)
    if pid in products:
        return pid, products[pid].product_name, f"클래스 '{key}' → 고정 표로 {pid}"
    return "", "", f"클래스 '{key}' 에 맞는 상품이 DB 에 없음"


def map_objects(objects: list[SceneObj], class_map: dict[str, str] | None = None) -> list[SceneObj]:
    return [replace(o, product_id=map_class(o.product_id, class_map)) for o in objects]


def filter_false_positives(objects: list[SceneObj], products: dict[str, ProductInfo],
                           reject_mm: float = 40.0) -> tuple[list[SceneObj], list[str]]:
    """측정 크기(작은 변부터 정렬)가 DB 크기와 reject_mm 넘게 다른 물체는 오검출로 보고 뺀다.

    - 인지가 크기를 안 주면(0) 거르지 않는다 (쿼터니언만 오는 경우)
    - DB 에 없는 product_id 는 그대로 둔다 (주문 매칭 단계에서 UNKNOWN_PRODUCT 처리)
    - reject_mm 기본 40mm: 측정 오차 6mm 보다 훨씬 크게 잡아, 사람 팔·키보드 같은 큰 오검출만 거른다 [확인 필요]
    """
    kept, warnings = [], []
    for o in objects:
        info = products.get(o.product_id)
        meas = sorted(v * 1000.0 for v in o.dims_m)
        if info is None or min(meas) <= 0:
            kept.append(o)
            continue
        ref = sorted(info.local_dims())
        diff = max(abs(a - b) for a, b in zip(meas, ref))
        if diff > reject_mm:
            warnings.append(f"{o.instance_id}({o.product_id}, 신뢰도 {o.confidence:.2f}) 오검출 의심으로 제외: "
                            f"측정 {[round(v) for v in meas]} vs DB {[round(v) for v in ref]} mm (차이 {diff:.0f} > {reject_mm:.0f})")
            continue
        kept.append(o)
    return kept, warnings
