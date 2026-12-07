"""계획 노드 결과(PlanResult)를 3D 뷰어 report 로 바꾸고, 실제 모양으로 보면 문제인 배치를 표시한다.

문제 판단 (바운딩 박스 좌표만으로, 실제 모양 기준):
  - 모서리로 섬   : 육각기둥이 꼭짓점 쪽(높이 93)이 위아래가 되게 놓임 → 넘어짐
  - 굴러감        : 눕힌 원기둥 · 원뿔대인데 굴러가는 방향 양쪽 중 하나라도 벽 · 물건으로 안 막힘
  - 둥근 물건 위  : 눕힌 원기둥 · 원뿔대 위에 올림 → 선 접촉, 미끄러짐
"""
from dataclasses import dataclass

from planner_harness import PRODUCTS

VIEW_ID = {'P001': 'pepero_almond', 'P002': 'OREO_original', 'P003': 'jelly_red',
           'P004': 'digestive', 'P006': 'chocobi', 'P007': 'chocopick'}
ROUND = ('cylinder', 'frustum')
TOUCH_MM = 2.0
HEX_CORNER_UP_MM = 90.0          # 초코비 DB 93 × 77: 높이가 이 이상이면 꼭짓점이 위아래


@dataclass(frozen=True)
class Box3:
    pid: str
    pos: tuple
    size: tuple

    @property
    def shape(self) -> str:
        return PRODUCTS[self.pid].shape

    @property
    def axis(self) -> int:
        """기둥 긴 축 (0 x, 1 y, 2 z). 상자형은 의미 없음."""
        return max(range(3), key=lambda i: self.size[i])

    @property
    def lying_round(self) -> bool:
        return self.shape in ROUND and self.axis != 2

    def hi(self, a: int) -> float:
        return self.pos[a] + self.size[a]


def _overlap(a0, a1, b0, b1) -> bool:
    return min(a1, b1) - max(a0, b0) > TOUCH_MM


def _side_blocked(b: Box3, others: list, inner, axis: int, side: int) -> bool:
    """axis 방향 side(−1 / +1) 쪽에 벽이나 물건이 바로 붙어 있나 (높이가 겹치는 것)."""
    face = b.pos[axis] if side < 0 else b.hi(axis)
    wall = 0.0 if side < 0 else inner[axis]
    if abs(face - wall) <= TOUCH_MM:
        return True
    other_axes = [a for a in range(3) if a != axis]
    for o in others:
        o_face = o.hi(axis) if side < 0 else o.pos[axis]
        if abs(o_face - face) <= TOUCH_MM and all(_overlap(b.pos[a], b.hi(a), o.pos[a], o.hi(a)) for a in other_axes):
            return True
    return False


def problems(b: Box3, all_boxes: list, inner) -> list[str]:
    out = []
    others = [o for o in all_boxes if o is not b]
    if b.shape == 'hex_prism' and b.axis != 2 and b.size[2] >= HEX_CORNER_UP_MM:
        out.append('모서리로 섬')
    if b.lying_round:
        roll_axis = 1 - b.axis                       # 눕힌 축과 수평으로 직각
        if not (_side_blocked(b, others, inner, roll_axis, -1) and _side_blocked(b, others, inner, roll_axis, +1)):
            out.append('굴러감')
    under = [o for o in others if abs(o.hi(2) - b.pos[2]) <= TOUCH_MM and b.pos[2] > TOUCH_MM
             and _overlap(b.pos[0], b.hi(0), o.pos[0], o.hi(0)) and _overlap(b.pos[1], b.hi(1), o.pos[1], o.hi(1))]
    if any(o.lying_round for o in under):
        out.append('둥근 물건 위')
    return out


def viewer_pose(b: Box3) -> dict:
    pose = {'axis': 'xyz'[b.axis] if PRODUCTS[b.pid].shape != 'box' else 'z'}
    if b.shape == 'frustum':
        pose['small_d'] = 40.0
    return pose


def report_from_plan(res, box_id: str, inner, title: str, note: str) -> dict:
    """PlanResult → 뷰어 report. 실패면 물건 없이 이유만."""
    boxes = [Box3(it.product_id, tuple(it.placement.pos_mm), tuple(it.placement.size_mm)) for it in res.items]
    steps, info = [], {}
    for n, (it, b) in enumerate(zip(res.items, boxes), start=1):
        iid = f'{VIEW_ID.get(b.pid, b.pid)}#{n}'
        bad = problems(b, boxes, inner)
        pos, size = [round(v, 1) for v in b.pos], [round(v, 1) for v in b.size]
        steps.append({'step': n, 'instance_id': iid, 'product_id': VIEW_ID.get(b.pid, b.pid),
                      'pos_mm': pos, 'size_mm': size, 'actual_pos_mm': pos, 'actual_size_mm': size,
                      'yaw_in_box_deg': 0.0, 'tipped': bool(it.placement.tipped),
                      'state': '문제: ' + ' · '.join(bad) if bad else '계획값', 'pose': viewer_pose(b)})
        info[iid] = {'shape': b.shape, 'weight_g': PRODUCTS[b.pid].weight_g, 'temperature': 'room', 'valuable': False}
    n_bad = sum(1 for s in steps if s['state'].startswith('문제'))
    summary = f"{title} · {'성공' if res.success else '실패: ' + res.message} · {len(steps)}개 · 문제 {n_bad}개"
    return {'box_id': box_id, 'box_name': box_id, 'box_inner_mm': list(inner), 'finished': bool(res.success),
            'tried': {box_id: bool(res.success)}, 'steps': steps, 'items_info': info, 'events': [],
            'result': {'final_json': {'packing_method': summary, 'why_this_box': note}}}
