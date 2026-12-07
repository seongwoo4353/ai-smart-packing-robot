"""6종 1개씩 섞기: 실제 모양 탐색(mix_search) 과 계획 노드(Phase 1 · 2) 결과를 뷰어 비교 report 로 저장.

  혼합6종_<상자>_P<n>_baseline = 실제 모양 탐색 (Phase 와 무관, 같은 배치를 두 번 저장해 짝을 맞춤)
  혼합6종_<상자>_P<n>_llm      = 계획 노드 Phase n
실행: python3 mix_reports.py   (상자당 수 분, ROS 환경 source 필요)
"""
import time

from mix_search import BOXES, PRODUCTS, search, solution_key
from planner_dense_reports import PLANNER_NOTE, save
from planner_harness import plan
from planner_reports import report_from_plan

PIDS = ['P002', 'P001', 'P003', 'P006', 'P007', 'P004']      # 오레오 · 빼빼로 · 마이쮸 · 초코비 · 초코픽 · 다이제
SHAPE_NOTE = ('실제 모양 탐색: 위에서 본 2 mm 높이지도에 물건별 실제 아랫면 · 윗면 모양을 넣고(원 · 육각 · 원뿔대), '
              '720 가지 순서 × 모든 자세 × 모든 자리를 시도. 옆 물건의 비스듬한 면에 맞물리는 자리도 찾음. '
              '눕힌 둥근 물건은 양옆이 막혀야 하고 그 위에는 안 쌓음. 손가락 자리 · 미는 동작은 무시.')


def shape_report(state, box_id: str, inner, n_orders: int, sec: float) -> dict:
    steps, info = [], {}
    for n, p in enumerate(state.placed if state else [], start=1):
        iid = f'{p.product.key}#{n}'
        pos, size = [round(v, 1) for v in p.pos_mm], [round(v, 1) for v in p.pose.size]
        steps.append({'step': n, 'instance_id': iid, 'product_id': p.product.key, 'pos_mm': pos, 'size_mm': size,
                      'actual_pos_mm': pos, 'actual_size_mm': size, 'yaw_in_box_deg': 0.0, 'tipped': p.pose.tipped,
                      'state': f'계산값 · {p.pose.label}', 'pose': p.pose.view})
        info[iid] = {'shape': p.product.shape, 'weight_g': 0, 'temperature': 'room', 'valuable': False}
    if state:
        height, vol = solution_key(state)
        summary = f'실제 모양 탐색 · 성공 · 6개 · 쌓인 높이 {height:.0f} mm · 들어가는 순서 {n_orders}/720 · {sec:.0f}s'
    else:
        summary = '실제 모양 탐색 · 실패: 어떤 순서 · 자세로도 6개가 다 안 들어감'
    return {'box_id': box_id, 'box_name': box_id, 'box_inner_mm': list(inner), 'finished': bool(state),
            'tried': {box_id: bool(state)}, 'steps': steps, 'items_info': info, 'events': [], 'mode': 'baseline',
            'result': {'final_json': {'packing_method': summary, 'why_this_box': SHAPE_NOTE}}}


def main() -> None:
    for box_id, inner in BOXES.items():
        t0 = time.monotonic()
        state, n_orders = search(inner)
        sec = time.monotonic() - t0
        base = shape_report(state, box_id, inner, n_orders, sec)
        line = [f'혼합6종_{box_id}: 실제 모양 {"성공" if state else "실패"} (순서 {n_orders}/720, {sec:.0f}s)']
        for phase in (1, 2):
            res = plan(PIDS, box_id, phase)
            rep = report_from_plan(res, box_id, inner, f'계획 노드 Phase {phase}', PLANNER_NOTE)
            rep['mode'] = 'llm'
            key = f'혼합6종_{box_id}_P{phase}'
            save(f'{key}_baseline', base)
            save(f'{key}_llm', rep)
            bad = sum(1 for s in rep['steps'] if s['state'].startswith('문제'))
            line.append(f'계획 P{phase} {"성공" if res.success else "실패"} {len(rep["steps"])}개 문제 {bad} ({res.method})')
        print(' · '.join(line), flush=True)


if __name__ == '__main__':
    main()
