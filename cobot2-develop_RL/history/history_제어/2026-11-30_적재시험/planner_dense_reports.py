"""같은 물건만 꽉 채우기를 '실제 계획 노드'(create_plan, Phase 1 · 2)로 돌려 뷰어 비교 report 를 만든다.

경우마다 폴더 두 개 (뷰어 비교 화면의 왼쪽 · 오른쪽):
  <물건>_<상자>_P<n>_baseline = 실제 모양 계산 (dense_shapes)
  <물건>_<상자>_P<n>_llm      = 계획 노드 Phase n 결과 (1개씩 늘려 가장 많이 들어간 계획)
실행: python3 planner_dense_reports.py   (수 분, ROS 환경 source 필요: packing_interfaces)
"""
import json
import time
from pathlib import Path

from dense_shapes import BOXES as SHAPE_BOXES, PRODUCTS as SHAPE_PRODUCTS, best_pattern
from make_reports import pattern_boxes, report as shape_report
from planner_harness import BOXES, plan
from planner_reports import report_from_plan

OUT = Path(__file__).resolve().parent / 'viewer_reports_compare'
PRODUCT_IDS = {'다이제': 'P004', '초코비': 'P006', '초코픽': 'P007'}
MAX_N = 14
PLANNER_NOTE = ('계획 노드: 물건을 직육면체(바운딩 박스)로 보고, 빈 공간도 직육면체로 나눠 채움. 목표 = 바닥 덮기 + 동작 시간. '
                'Phase 1 = 모든 모양을 상자로 봄 · 눕히기 가능 / Phase 2 = 실제 모양 · 둥근 물건 눕히기 금지. '
                '물건 6개 이상이면 exact 대신 EMS.')
SHAPE_NOTE = ('실제 모양 계산: 원 · 정육각형 · 원뿔대의 꽉 차는 무늬(엇갈림 · 벌집 · 위아래 번갈아)를 직접 계산. '
              '눕힌 원은 홈에만 쌓음. 손가락 자리 · 미는 동작은 무시한 상한.')


def max_planner_result(pid: str, box_id: str, phase: int):
    """1개부터 늘려 성공한 마지막 계획. (개수, PlanResult 또는 마지막 실패)."""
    best_n, best, last = 0, None, None
    for n in range(1, MAX_N + 1):
        res = plan([pid] * n, box_id, phase, seed=n)
        last = res
        if not res.success:
            break
        best_n, best = n, res
    return best_n, best or last


def save(name: str, rep: dict) -> None:
    d = OUT / name
    d.mkdir(parents=True, exist_ok=True)
    (d / 'report.json').write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding='utf-8')


def main() -> None:
    inner = {b.box_id: (b.length, b.width, b.height) for b in BOXES}
    shape_box_name = {name.split()[0]: name for name in SHAPE_BOXES}
    for full_name in SHAPE_PRODUCTS:
        product = full_name.split()[0]
        for box_id, box_name in shape_box_name.items():
            pattern = best_pattern(full_name, SHAPE_BOXES[box_name])
            for phase in (1, 2):
                t0 = time.monotonic()
                n, res = max_planner_result(PRODUCT_IDS[product], box_id, phase)
                key = f'{product}_{box_id}_P{phase}'
                shape_rep = shape_report('baseline', product, box_name,
                                         pattern_boxes(pattern, product == '초코픽') if pattern else [],
                                         f'실제 모양 · {pattern.name if pattern else "안 들어감"} · '
                                         f'{pattern.count if pattern else 0}개')
                shape_rep['result']['final_json']['why_this_box'] = SHAPE_NOTE
                save(f'{key}_baseline', shape_rep)
                rep = report_from_plan(res, box_id, inner[box_id], f'계획 노드 Phase {phase} · 최대 {n}개', PLANNER_NOTE)
                rep['mode'] = 'llm'
                save(f'{key}_llm', rep)
                bad = sum(1 for s in rep['steps'] if s['state'].startswith('문제'))
                print(f'{key}: 실제 모양 {pattern.count if pattern else 0} · 계획 {n}개 (문제 {bad}) · '
                      f'{getattr(res, "method", "")} · {time.monotonic() - t0:.0f}s', flush=True)


if __name__ == '__main__':
    main()
