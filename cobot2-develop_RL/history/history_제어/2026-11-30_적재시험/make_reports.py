"""꽉 채우기 결과를 plan-agents 3D 뷰어 형식(report.json)으로 저장한다.

  python3 make_reports.py            → viewer_reports/<경우>/report.json
  python3 viewer/view3d_shapes.py viewer_reports --open

뷰어(view3d_shapes.py)는 plan-agents tools/view3d.py 의 작업 폴더 복사본에 '눕힌 원통 · 육각 · 원뿔대' 그리기를 더한 것.
각 물건 step 에 pose = {axis, small_d, flip} 을 넣는다 (axis = 기둥의 긴 축, 상자 좌표).
"""
import json
from pathlib import Path

from dense_shapes import (BOXES, CYL_D, FRUSTUM_D_BIG, FRUSTUM_D_SMALL, HEX_FLATS, HEX_SIDE, PRODUCTS,
                          best_pattern)

OUT = Path(__file__).resolve().parent / 'viewer_reports'

# 제품 표 이름(dense_shapes.PRODUCTS 키) → 뷰어용 id · 모양
META = {
    '다이제': {'product_id': 'digestive', 'shape': 'cylinder', 'weight_g': 0},
    '초코비': {'product_id': 'chocobi', 'shape': 'hex_prism', 'weight_g': 0},
    '초코픽': {'product_id': 'chocopick', 'shape': 'frustum', 'weight_g': 45},
}


# ------------------------------------------------------------------ 2D 무늬 → 3D 물건
def cross_size(kind: str) -> tuple[float, float]:
    """단면(또는 바닥 무늬) 가로 · 세로 크기. 육각 flat = 꼭짓점이 가로 방향."""
    if kind == 'circle':
        return CYL_D, CYL_D
    if kind == 'hex_flat':
        return 2 * HEX_SIDE, HEX_FLATS
    if kind == 'hex_pointy':
        return HEX_FLATS, 2 * HEX_SIDE
    return FRUSTUM_D_BIG, FRUSTUM_D_BIG        # frustum_up / frustum_down / 눕힌 원뿔대(원 근사)


def pattern_boxes(pattern, frustum: bool) -> list[tuple[tuple, tuple, dict]]:
    """무늬 → [(최소 모서리, 크기, pose)]. 아래 층 · 앞쪽부터."""
    out = []
    for shape in pattern.shapes:
        cw, ch = (FRUSTUM_D_BIG, FRUSTUM_D_BIG) if frustum and shape.kind == 'circle' else cross_size(shape.kind)
        u0, v0 = shape.x - cw / 2, shape.y - ch / 2
        pose = {'axis': pattern.axis}
        if frustum:
            pose.update(small_d=FRUSTUM_D_SMALL, flip=shape.kind == 'frustum_down')
        for layer in range(pattern.layers):
            for k in range(pattern.along):
                out.append(_place(pattern.axis, pattern.length, u0, v0, cw, ch, layer, k, pose))
    return sorted(out, key=lambda b: (round(b[0][2]), b[0][1], b[0][0]))


def _place(axis, length, u0, v0, cw, ch, layer, k, pose):
    """무늬 좌표 (u, v) 를 상자 좌표로. 세움: u = x, v = y / 눕힘: u = 단면 가로, v = 높이."""
    if axis == 'z':
        return (u0, v0, layer * length), (cw, ch, length), pose
    if axis == 'x':
        return (k * length, u0, v0), (length, cw, ch), pose
    return (u0, k * length, v0), (cw, length, ch), pose


# ------------------------------------------------------------------ 방향 섞기 (계획 예비 탐색 좌표, 안정한 것만)
MIXED = {
    ('다이제', 'B001 (1호)'): [((0, 0, 0), (70, 106, 70)), ((70, 0, 0), (106, 70, 70)),
                              ((70, 70, 0), (70, 106, 70)), ((140, 70, 0), (70, 106, 70))],
    ('초코비', 'B003 (2-1호)'): [((0, 0, 0), (93, 129, 77)), ((93, 0, 0), (93, 129, 77)),
                               ((0, 129, 0), (129, 93, 77)), ((186, 0, 0), (129, 93, 77)),
                               ((129, 129, 0), (129, 93, 77))],
}


def mixed_boxes(rows) -> list[tuple[tuple, tuple, dict]]:
    """바운딩 박스만 있는 배치: 가장 긴 변을 기둥 축으로 본다."""
    out = []
    for pos, size in rows:
        axis = 'xyz'[max(range(3), key=lambda i: size[i])]
        out.append((tuple(map(float, pos)), tuple(map(float, size)), {'axis': axis}))
    return out


# ------------------------------------------------------------------ report.json
def report(case: str, product: str, box_name: str, boxes: list, note: str) -> dict:
    meta = META[product]
    inner = BOXES[box_name]
    steps, info = [], {}
    for n, (pos, size, pose) in enumerate(boxes, start=1):
        iid = f"{meta['product_id']}#{n}"
        steps.append({'step': n, 'instance_id': iid, 'product_id': meta['product_id'],
                      'pos_mm': [round(v, 1) for v in pos], 'size_mm': [round(v, 1) for v in size],
                      'actual_pos_mm': [round(v, 1) for v in pos], 'actual_size_mm': [round(v, 1) for v in size],
                      'yaw_in_box_deg': 0.0, 'tipped': pose['axis'] != 'z', 'state': '계산값', 'pose': pose})
        info[iid] = {'shape': meta['shape'], 'weight_g': meta['weight_g'], 'temperature': 'room', 'valuable': False}
    box_id = box_name.split()[0]
    return {'box_id': box_id, 'box_name': box_name, 'box_inner_mm': list(inner), 'finished': True,
            'tried': {box_id: True}, 'steps': steps, 'items_info': info, 'mode': case,
            'events': [], 'result': {'final_json': {'packing_method': note}}}


def save(name: str, rep: dict) -> None:
    d = OUT / name
    d.mkdir(parents=True, exist_ok=True)
    (d / 'report.json').write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding='utf-8')


def main() -> None:
    for full_name in PRODUCTS:
        product = full_name.split()[0]
        for box_name, box in BOXES.items():
            pattern = best_pattern(full_name, box)
            if pattern is None:
                continue
            boxes = pattern_boxes(pattern, frustum=product == '초코픽')
            save(f"{product}_{box_name.split()[0]}_실제모양", report('실제모양', product, box_name, boxes,
                                                                f'{pattern.name} · {pattern.count}개'))
    for (product, box_name), rows in MIXED.items():
        save(f"{product}_{box_name.split()[0]}_방향섞기", report('방향섞기', product, box_name, mixed_boxes(rows),
                                                             f'계획 예비 탐색 좌표 (불안정 자세 제외) · {len(rows)}개'))
    print(f'저장: {OUT} ({len(list(OUT.glob("*/report.json")))}개)')


if __name__ == '__main__':
    main()
