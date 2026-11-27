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
# 물건 4종(18:25 결정): 빼빼로 · 오레오 · 몽쉘 · 마이쮸. 빼빼로만 학습 확인, 나머지 클래스 이름은 [미정]
CLASS_TO_PRODUCT_DEFAULT = {
    # 상품 DB명(product_id, 2026-11-27): pepero_almond · OREO_original · pie(몽쉘) · jelly_red(마이쮸)
    "peppero_almond": "pepero_almond",   # 확인됨 (best.pt names = {0: 'peppero_almond'})
    "pepero_almond": "pepero_almond",
    "oreo": "OREO_original",             # [미정] 인지 파트 클래스 이름 확정 후 수정
    "OREO_original": "OREO_original",
    "monshell": "pie",                   # [미정]
    "pie": "pie",
    "mychew": "jelly_red",               # [미정] 예: mychew_grape
    "mychew_grape": "jelly_red",
    "jelly_red": "jelly_red",
}


def map_class(label: str, class_map: dict[str, str] | None = None) -> str:
    """YOLO 클래스 이름(또는 이미 product_id)을 product_id 로. 모르는 이름은 그대로 돌려준다."""
    m = class_map or CLASS_TO_PRODUCT_DEFAULT
    key = (label or "").strip()
    return m.get(key, m.get(key.lower(), key))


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
