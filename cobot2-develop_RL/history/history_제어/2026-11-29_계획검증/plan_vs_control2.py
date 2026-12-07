import sys, collections, random, math
exec(open('plan_vs_control.py').read().split("orders = [")[0])
from dataclasses import replace as _r
loose = _r(pcfg, motion=_r(pcfg.motion, reach_max_mm=5000.0))   # 계획 도달 검사만 끈 것
orders = [['P002', 'P001'], ['P002', 'P001', 'P003'], ['P001', 'P003'], ['P002'], ['P001'], ['P001', 'P001'], ['P002', 'P002', 'P001']]
rnd = random.Random(7)
stat = collections.Counter(); why = collections.Counter(); shown = 0
for t in range(70):
    pids = orders[t % len(orders)]
    objs = scene(pids, rnd)
    res = plan_in_boxes(dict(collections.Counter(pids)), objs, products, boxes, pcfg, 'simple', '')
    if res.success:
        continue
    bad = next((tr for tr in res.box_traces if '도달 불가' in tr), res.message)
    r2 = plan_in_boxes(dict(collections.Counter(pids)), objs, products, boxes, loose, 'simple', '')
    if not r2.success:
        stat['도달 검사 빼도 계획 실패'] += 1; continue
    g = plan_goal(to_msg(r2, {}), ccfg)
    far = max(math.hypot(o.x_m, o.y_m) * 1000 for o in objs)
    if g.failure is None:
        stat['계획 "도달 불가" · 제어 OK'] += 1
        if shown < 4:
            shown += 1
            print(f'  예: {"+".join(NAME[p] for p in pids)} → 제어는 {r2.box.box_id} 로 가능 | 가장 먼 물건 수평 {far:.0f} mm | 계획 이유: {bad[:120]}')
    else:
        stat['둘 다 안 됨'] += 1; why[g.failure.message.split(':')[0][:40]] += 1
print('== 계획이 실패한 장면', dict(stat)); print('== 둘 다 안 된 이유 (제어)', dict(why))
