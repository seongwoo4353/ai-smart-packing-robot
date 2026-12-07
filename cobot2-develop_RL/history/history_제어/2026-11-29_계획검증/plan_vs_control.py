"""계획 알고리즘(실제 노드와 같은 상자 자리) 결과를 제어 plan_goal 에 그대로 넣어 판단이 갈리는 곳을 찾는다.
계획 · 제어 코드는 읽기만 (import 해서 호출)."""
import collections, os, random, sys
from types import SimpleNamespace as NS
PL, RC = sys.argv[1], sys.argv[2]
sys.path[:0] = [PL, RC]
from packing_planner.box_frame import box_poses_from_specs
from packing_planner.grasp import SceneObj
from packing_planner.ontology import load_box_seed, load_product_seed
from packing_planner.planner import PlannerConfig, plan_in_boxes
from packing_planner.transforms import quat_from_yaw
from robot_control.config import load_config
from robot_control.pack_plan import plan_goal

cdir = os.path.join(PL, 'config')
products = load_product_seed(os.path.join(cdir, 'mongo_seed.json'), os.path.join(cdir, 'ontology_seed.json'))
boxes = load_box_seed(os.path.join(cdir, 'mongo_seed.json'))
import yaml
from packing_planner.packing_planner_node import DEFAULTS, PlannerNode
def _flat(d, pre=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict): out.update(_flat(v, pre + k + '.'))
        else: out[pre + k] = v
    return out
_params = dict(DEFAULTS)
_params.update(_flat(yaml.safe_load(open(os.path.join(cdir, 'planner.yaml')))['planner']['ros__parameters']))
# robot_test.launch.py 가 넣는 값 (control:=robot 시험과 같게)
_params.update({'motion.finger_axis': 'x', 'gripper.approach_open_max': False})
_fake = NS(_p=lambda name: _params[name])
pcfg = PlannerNode._load_config(_fake)
from dataclasses import replace as _rep
pcfg = _rep(pcfg, box_poses=box_poses_from_specs(boxes), table_check='off')
print('계획 설정: 손가락 여유', pcfg.gripper.finger_clearance_mm, '· 간격', pcfg.packing.tolerance_mm, '· 도달', pcfg.motion.reach_min_mm, '~', pcfg.motion.reach_max_mm, '· Y− 규칙', pcfg.motion.enforce_negative_y, '· 세우기', pcfg.tipping.enabled)
ccfg = load_config(os.path.join(RC, 'config', 'robot.yaml'))
NAME = {'P001': '빼빼로', 'P002': '오레오', 'P003': '마이쮸'}

def scene(pids, rnd):
    objs, used = [], []
    for k, pid in enumerate(pids):
        p = products[pid]
        for _ in range(200):
            x, y = rnd.uniform(0.42, 0.68), rnd.uniform(-0.33, -0.08)
            if all(abs(x - u) > 0.13 or abs(y - v) > 0.13 for u, v in used):
                break
        used.append((x, y))
        yaw = rnd.choice([0.0, 1.5708]) + rnd.uniform(-0.08, 0.08)
        objs.append(SceneObj(f'I{k}', pid, 0.95, x, y, 0.034 + p.height_mm / 2000, yaw,
                             (p.length_mm / 1000, p.width_mm / 1000, p.height_mm / 1000), quat_from_yaw(yaw), 'PR'))
    return objs

def to_msg(res, objs_by_id):
    bp = pcfg.pose_for(res.box)
    q = quat_from_yaw(bp.yaw)
    items = []
    for it in res.items:
        p, o = it.placement, it.pick_obj
        tp = getattr(it, 'tool_push', None)
        items.append(NS(sequence=it.sequence, instance_id=it.instance_id, product_id=it.product_id,
            pick_pose=NS(pose=NS(position=NS(x=o.x_m, y=o.y_m, z=o.z_m), orientation=NS(x=o.quat[0], y=o.quat[1], z=o.quat[2], w=o.quat[3]))),
            place_center_mm=NS(x=p.pos_mm[0] + p.size_mm[0] / 2, y=p.pos_mm[1] + p.size_mm[1] / 2, z=p.pos_mm[2]),
            placed_size_mm=NS(x=p.size_mm[0], y=p.size_mm[1], z=p.size_mm[2]),
            yaw_in_box_deg=float(p.yaw_in_box_deg or 0.0),
            grip_axis_on_object={0: 'length', 1: 'width', 2: 'height'}.get(p.grip_axis_local, ''),
            grip_axis_in_box='xy'[p.grip_axis_box] if p.grip_axis_box in (0, 1) else '',
            gripper_open_width_mm=float(it.open_width_mm), gripper_grip_width_mm=float(it.grip_width_mm),
            gripper_release_width_mm=float(it.release_width_mm or it.open_width_mm),
            tipped=bool(p.tipped), place_method='push_down' if p.item.push_down else ('tool_push' if tp else ''),
            use_grip_point=False))
    return NS(order_id='T', box_id=res.box.box_id, replan_count=0,
              box_inner_mm=NS(x=res.box.inner_mm[0], y=res.box.inner_mm[1], z=res.box.inner_mm[2]),
              box_pose=NS(position=NS(x=bp.x, y=bp.y, z=bp.z), orientation=NS(x=q[0], y=q[1], z=q[2], w=q[3])),
              items=items)

orders = [['P002', 'P001'], ['P002', 'P001', 'P003'], ['P001', 'P003'], ['P002'], ['P001'], ['P001', 'P001'], ['P002', 'P002', 'P001']]
rnd = random.Random(7)
box_by_order = collections.defaultdict(collections.Counter)
outcome, reasons, methods = collections.Counter(), collections.Counter(), collections.Counter()
N = int(sys.argv[3])
for t in range(N):
    pids = orders[t % len(orders)]
    objs = scene(pids, rnd)
    res = plan_in_boxes(dict(collections.Counter(pids)), objs, products, boxes, pcfg, 'simple', '')
    key = '+'.join(NAME[p] for p in pids)
    if not res.success:
        box_by_order[key][res.error_code] += 1; outcome['계획 실패'] += 1; continue
    box_by_order[key][res.box.box_id] += 1
    msg = to_msg(res, {o.instance_id: o for o in objs})
    for it in msg.items:
        methods[it.place_method or ('tipped' if it.tipped else '보통')] += 1
    g = plan_goal(msg, ccfg)
    if g.failure is None:
        outcome['계획 OK · 제어 OK'] += 1
    else:
        outcome['계획 OK · 제어 거절'] += 1
        msg_ = g.failure.message
        code = msg_.split(':')[0].split(' ')[0]
        reasons[f'{code} [{g.failure.stage}]'] += 1
        if reasons[f'{code} [{g.failure.stage}]'] <= 2:
            print('   예:', key, res.box.box_id, '→', msg_[:150])
print('\n== 주문별 계획이 고른 상자 (물건 위치 · 방향만 바꿔 가며)')
for k, c in box_by_order.items(): print(f'  {k:14} {dict(c)}')
print('== 결과', dict(outcome))
print('== 제어가 거절한 이유', dict(reasons))
print('== 계획이 보낸 놓는 방법', dict(methods))
